/**
 * @file statistic.hpp
 * @brief Runtime service-layer telemetry: CPU load, stack/heap memory, PVT jitter, and resource top-k.
 *
 * Can be enabled or disabled dynamically at run time (`enable()` / `disable()`), mirroring raw
 * recording under `gnss_hal`. Runs on two isolated background threads so neither `main()` nor any
 * receiver / tick / consumer thread is impacted:
 *   1. `feature<statistic, 16U>` thread: consumes per-port `location` (`received_at` arrival jitter
 *      via one `castle::dsa::t_digest<float, 64U>` per UART port) and `hal_status`, folds atomic
 *      request deltas into `castle::dsa::top_k<data::resource_id, 8U>`, and formats periodic reports.
 *   2. Dedicated `perf_monitor_` (`castle::perf::basic_perf_monitor`) thread (`gnss_perf_mon`):
 *      samples per-core and per-thread CPU utilisation plus per-thread stack high-water mark and
 *      heap usage on Embedded Linux and Zephyr RTOS, publishing results through lock-free
 *      `data_slot`s.
 */
#ifndef GNSS_SERVICE_STATISTIC_HPP
#define GNSS_SERVICE_STATISTIC_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/service/feature.hpp"

#include "castle/dsa/array.hpp"
#include "castle/dsa/t_digest.hpp"
#include "castle/dsa/top_k.hpp"
#include "castle/dsa/vector.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/utility/string_builder.hpp"
#include "castle_ext/data/data_slot.hpp"
#include "castle_ext/perf/perf.hpp"

#include <stdint.h>

namespace gnss
{
namespace service
{

namespace statistic_types
{

/** @brief Maximum number of OS threads sampled per CPU and stack report. */
static constexpr castle::size_type max_threads = castle::perf::default_max_threads;
/** @brief Maximum number of CPU cores tracked by `cpu_summary`. */
static constexpr castle::size_type max_cores = castle::perf::default_max_cores;
/** @brief Centroid capacity of each per-port `castle::dsa::t_digest` PVT jitter estimator. */
static constexpr castle::size_type jitter_capacity = 64U;
/** @brief Tracked bucket capacity of the Space-Saving `castle::dsa::top_k` resource tracker. */
static constexpr castle::size_type top_k_capacity = 8U;
/** @brief Number of heaviest APIs/resources exported in each `report::top_resources` vector. */
static constexpr castle::size_type top_reported = 3U;

/** @brief Per-thread CPU utilization sample type from `castle::perf`. */
using thread_cpu_stat = castle::perf::basic_thread_cpu_stat<>;
/** @brief Process-wide and per-thread CPU utilization summary type. */
using cpu_summary = castle::perf::basic_cpu_summary<max_threads, max_cores>;
/** @brief Per-thread stack high-water mark / resident usage sample type. */
using thread_stack_stat = castle::perf::basic_thread_stack_stat<>;
/** @brief Process heap allocation and resident memory statistics type. */
using heap_stat = castle::perf::heap_stat;
/** @brief Combined heap and per-thread stack memory telemetry summary type. */
using memory_summary = castle::perf::basic_memory_summary<max_threads>;

/**
 * @brief Statistical summary of incoming `NAV-PVT` arrival-interval jitter on one UART port.
 *
 * Quantiles (`cep50`..`cep99`) and cumulative distribution fractions (`within_10ms`..`within_35ms`)
 * are estimated online in bounded memory via `castle::dsa::t_digest<float, jitter_capacity>`.
 */
struct pvt_jitter_stat
{
    /** @brief Logical UART port index (`0` or `1`) summarized by this record. */
    port_index port = control_port;
    /** @brief Number of inter-PVT arrival intervals accumulated in the digest. */
    uint32_t samples = 0U;
    /** @brief Nominal PVT epoch interval [ms] (configured or auto-detected from `iTOW`). */
    gnss::milliseconds expected_period{0};
    /** @brief Minimum observed absolute arrival jitter `|interval - expected|` [ms]. */
    float min_ms = 0.0F;
    /** @brief Maximum observed absolute arrival jitter `|interval - expected|` [ms]. */
    float max_ms = 0.0F;
    /** @brief Arithmetic mean of absolute arrival jitter [ms]. */
    float mean_ms = 0.0F;
    /** @brief 50th-percentile (median) absolute arrival jitter [ms]. */
    float cep50_ms = 0.0F;
    /** @brief 68th-percentile (1-sigma equivalent) absolute arrival jitter [ms]. */
    float cep68_ms = 0.0F;
    /** @brief 95th-percentile absolute arrival jitter [ms]. */
    float cep95_ms = 0.0F;
    /** @brief 99th-percentile absolute arrival jitter [ms]. */
    float cep99_ms = 0.0F;
    float within_10ms = 0.0F;   /**< Fraction [0..1] of PVT intervals within +/- 10 ms. */
    float within_25ms = 0.0F;   /**< Fraction [0..1] of PVT intervals within +/- 25 ms (u-blox 95% KPI). */
    float within_35ms = 0.0F;   /**< Fraction [0..1] of PVT intervals within +/- 35 ms. */
};

/**
 * @brief Usage frequency entry for one heavily requested `data::resource_id` slot or API.
 */
struct resource_usage
{
    /** @brief Tracked data-store slot or HAL/service API identifier. */
    data::resource_id id = data::resource_id::store_location;
    /** @brief Space-Saving estimated request count (upper bound). */
    uint32_t count = 0U;
    /** @brief Guaranteed minimum request count (`count - overestimation_error`). */
    uint32_t guaranteed = 0U;
};

/**
 * @brief Complete point-in-time service telemetry snapshot published by `service::statistic`.
 */
struct report
{
    /** @brief Monotonic timestamp when this report was assembled [ms]. */
    gnss::milliseconds stamp{0};
    /** @brief True if runtime telemetry collection was enabled when this report was emitted. */
    bool enabled = false;
    /** @brief Latest CPU utilization snapshot from `gnss_perf_mon`. */
    cpu_summary cpu{};
    /** @brief Latest heap and thread-stack usage snapshot from `gnss_perf_mon`. */
    memory_summary memory{};
    pvt_jitter_stat jitter{};                                     /**< Control-port (port 0) summary. */
    castle::dsa::array<pvt_jitter_stat, max_ports> port_jitter{}; /**< Per-UART-port jitter summaries. */
    /** @brief Total resource/API requests accumulated since enable or last `reset()`. */
    uint64_t total_requests = 0U;
    /** @brief Top `top_reported` most frequently accessed resources/APIs ordered by count. */
    castle::dsa::vector<resource_usage, top_reported> top_resources{};
};

} // namespace statistic_types

/**
 * @brief Runtime telemetry service feature collecting CPU load, memory footprints, PVT jitter, and top-k API usage.
 *
 * Splits work across `gnss_stat` (feature event-handler thread) and `gnss_perf_mon` (`perf_monitor_type`
 * sampler thread) and publishes zero-copy `report` snapshots via `report_slot_`.
 */
class statistic final
    : public feature<statistic, 16U, static_cast<castle::size_type>(GNSS_CFG_STATISTIC_STACK_SIZE)>
{
    friend class feature<statistic, 16U, static_cast<castle::size_type>(GNSS_CFG_STATISTIC_STACK_SIZE)>;

public:
    /** @brief Re-exported maximum tracked thread count. */
    static constexpr castle::size_type max_threads = statistic_types::max_threads;
    /** @brief Re-exported maximum tracked CPU core count. */
    static constexpr castle::size_type max_cores = statistic_types::max_cores;
    /** @brief Re-exported `t_digest` centroid capacity per port. */
    static constexpr castle::size_type jitter_capacity = statistic_types::jitter_capacity;
    /** @brief Re-exported Space-Saving `top_k` bucket capacity. */
    static constexpr castle::size_type top_k_capacity = statistic_types::top_k_capacity;
    /** @brief Re-exported count of top resources included in `report`. */
    static constexpr castle::size_type top_reported = statistic_types::top_reported;

    /** @brief Re-exported per-thread CPU stat type. */
    using thread_cpu_stat = statistic_types::thread_cpu_stat;
    /** @brief Re-exported CPU summary type. */
    using cpu_summary = statistic_types::cpu_summary;
    /** @brief Re-exported per-thread stack stat type. */
    using thread_stack_stat = statistic_types::thread_stack_stat;
    /** @brief Re-exported heap stat type. */
    using heap_stat = statistic_types::heap_stat;
    /** @brief Re-exported memory summary type. */
    using memory_summary = statistic_types::memory_summary;
    /** @brief Re-exported per-port PVT jitter stat type. */
    using pvt_jitter_stat = statistic_types::pvt_jitter_stat;
    /** @brief Re-exported top-k resource usage entry type. */
    using resource_usage = statistic_types::resource_usage;
    /** @brief Re-exported telemetry report snapshot type. */
    using report = statistic_types::report;

    /**
     * @brief Constructs the `statistic` feature bound to `config` and `store`.
     *
     * @param config Sampling/reporting intervals and boot-enable configuration.
     * @param store Central data store supplying `location`, `hal_status`, and atomic request counts.
     */
    statistic(const config::statistic_config& config, data::store& store) noexcept;

    /**
     * @brief Initializes `perf_monitor_`, attaches store subscriptions, and optionally calls `enable()`
     *        when `config_.enabled_on_boot` is set (or shuts down both threads when `config_.enabled` is false).
     *
     * @return `castle::status::ok` on success, or an initialization/attachment error code.
     */
    castle::status init() noexcept;
    /**
     * @brief Periodic 10 ms tick hook (runs on `gnss_tick` thread); triggers `perf_monitor_` sampling
     *        every `cpu_sample_period` and posts `emit_report()` every `report_period` while enabled.
     *
     * @param delta Elapsed monotonic duration since the previous tick [ms].
     */
    void update(gnss::milliseconds delta) noexcept;

    /**
     * @brief Dynamically enables runtime telemetry collection and periodic log/snapshot reporting (thread-safe).
     *
     * Resets CPU/jitter/request baselines on `false -> true` transition.
     *
     * @return `ok` on success, `unsupported` when disabled at build/config level, or `invalid_state` if stopped.
     */
    castle::status enable() noexcept;

    /**
     * @brief Dynamically disables runtime telemetry collection and emits one final report (thread-safe).
     *
     * @return `ok` on success, `unsupported` when disabled at build/config level, or `invalid_state` if stopped.
     */
    castle::status disable() noexcept;

    /**
     * @brief Clears accumulated PVT jitter digests, Space-Saving `top_k` counts, and CPU baselines (thread-safe).
     *
     * @return `ok` on success, `unsupported` when disabled at build/config level, or `invalid_state` if stopped.
     */
    castle::status reset() noexcept;

    /**
     * @brief Returns whether runtime telemetry collection is currently enabled (thread-safe).
     *
     * @return `true` when both `config_.enabled` and the runtime `enabled_` flag hold.
     */
    bool enabled() const noexcept;

    /**
     * @brief Returns a wait-free zero-copy snapshot of the most recently emitted telemetry `report`.
     *
     * Records `resource_id::statistic_query` when `config_.enabled` is true.
     *
     * @return `castle_ext::data::snapshot<report>` pinning the latest published report buffer.
     */
    castle_ext::data::snapshot<report> latest_report() const noexcept;

private:
    /** @brief Background CPU and memory sampler instantiation (`gnss_perf_mon` thread). */
    using perf_monitor_type =
        castle::perf::basic_perf_monitor<max_threads,
                                         max_cores,
                                         castle::perf::default_thread_name_capacity,
                                         2U,
                                         4U,
                                         static_cast<castle::size_type>(GNSS_CFG_PERF_MONITOR_STACK_SIZE)>;
    /** @brief Streaming quantile digest type used for per-port PVT arrival jitter. */
    using digest_type = castle::dsa::t_digest<float, jitter_capacity>;
    /** @brief Space-Saving heavy-hitter tracker type for `data::resource_id` requests. */
    using top_k_type = castle::dsa::top_k<data::resource_id, top_k_capacity>;

    /**
     * @brief Per-UART-port PVT jitter tracking state owned exclusively by the `gnss_stat` thread.
     */
    struct port_jitter_state
    {
        /** @brief Online `t_digest` accumulating `|interval_ms - expected_ms|` samples. */
        digest_type digest{};
        /** @brief Last processed `data_slot<location>` generation number on this port. */
        uint32_t last_generation = 0U;
        /** @brief Last observed `port_status::open_count` (resets delta baseline on port reopen). */
        uint32_t last_open_count = 0U;
        /** @brief `received_at` timestamp of the previous PVT sample on this port [ms]. */
        gnss::milliseconds prev_rx{0};
        /** @brief `gps_time_of_week` (`iTOW`) of the previous PVT sample [ms]. */
        data::tow_milliseconds prev_itow{0U};
        /** @brief Auto-detected nominal PVT epoch period derived from `iTOW` deltas [ms]. */
        gnss::milliseconds auto_period{100};
        /** @brief True once `prev_rx` and `prev_itow` hold a valid predecessor sample. */
        bool has_prev = false;
    };

    /** @brief Feature-thread update handler consuming untracked `hal_status`, `location`, and request deltas. */
    void on_updates(const update_set& changes) noexcept;
    /** @brief Feature-thread suspend hook invalidating previous-PVT delta baselines across sleep. */
    void on_suspend() noexcept;
    /** @brief Feature-thread resume hook clearing PVT baselines and resetting CPU sample baselines. */
    void on_resume() noexcept;
    /** @brief Feature-thread shutdown hook disabling telemetry and joining `perf_monitor_`. */
    void on_shutdown() noexcept;

    /** @brief Feature-thread handler initializing a fresh telemetry session upon `enable()`. */
    void handle_enable() noexcept;
    /** @brief Feature-thread handler flushing a final telemetry report upon `disable()`. */
    void handle_disable() noexcept;
    /** @brief Feature-thread handler clearing digests and request baselines upon `reset()`. */
    void handle_reset() noexcept;
    /** @brief Computes arrival jitter for a newly published `location` on `port_idx` and feeds `digest`. */
    void record_pvt_sample(port_index port_idx) noexcept;
    /** @brief Extracts quantiles and CDF thresholds from `pvt_ports_[port_idx].digest`. */
    pvt_jitter_stat summarize_port_jitter(port_index port_idx) noexcept;
    /** @brief Folds atomic `store::request_count()` deltas since the previous harvest into `resources_`. */
    void harvest_resource_requests() noexcept;
    /** @brief Assembles `report_scratch_`, publishes it to `report_slot_`, and logs 4 summary lines. */
    void emit_report() noexcept;
    /** @brief Clears `resources_`, per-port digests, and rebases `last_request_counts_` to current store totals. */
    void reset_feature_session() noexcept;
    /** @brief Marks `has_prev = false` on all ports so the next fix starts a fresh interval pair. */
    void clear_prev_pvt() noexcept;

    /** @brief Telemetry period and boot-activation configuration node. */
    const config::statistic_config& config_;

    // Dedicated CPU/memory sampling monitor (`gnss_perf_mon`) + lock-free report slot.
    /** @brief Dedicated background CPU and memory sampler (`gnss_perf_mon`). */
    perf_monitor_type perf_monitor_{};
    /** @brief Wait-free multi-reader slot publishing `report` snapshots to external callers. */
    castle_ext::data::data_slot<report, 2U> report_slot_{};

    // Feature-thread state (kept off the feature stack for small RTOS stacks).
    /** @brief Per-port jitter digests and predecessor timestamps. */
    castle::dsa::array<port_jitter_state, max_ports> pvt_ports_{};
    /** @brief Space-Saving top-k frequency estimator over `data::resource_id`. */
    top_k_type resources_{};
    /** @brief Previous `store::request_count()` values used to compute wrap-safe unsigned deltas. */
    castle::dsa::array<uint32_t, data::resource_count> last_request_counts_{};
    /** @brief Reusable report buffer kept as a member to avoid large RTOS stack frames. */
    report report_scratch_{};
    /** @brief Reusable line builder kept as a member to avoid 480-byte stack frames on `gnss_stat`. */
    castle::string_builder<480U> report_line_{};
    /** @brief Last seen `hal_status::mode_generation` used to clear PVT baselines on replay switches. */
    uint32_t last_mode_generation_ = 0U;

    // Cross-thread / tick-thread state.
    /** @brief Atomic runtime enable state toggled by `enable()` and `disable()`. */
    castle::atomic<bool> enabled_{false};
    /** @brief Coalescing flag preventing duplicate `emit_report()` events in `gnss_stat`'s queue. */
    castle::atomic<bool> report_posted_{false};
    /** @brief Elapsed tick time since the last `perf_monitor_.request_sample()` trigger [ms]. */
    gnss::milliseconds cpu_elapsed_{0};
    /** @brief Elapsed tick time since the last `emit_report()` trigger [ms]. */
    gnss::milliseconds report_elapsed_{0};
};

} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_STATISTIC_HPP
