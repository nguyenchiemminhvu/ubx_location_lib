/**
 * @file waypoint_list.hpp
 * @brief Records a waypoint list of pearls: one pearl whenever the vehicle moved >= 50 m.
 *
 * On each valid location (feature thread) the Vincenty distance and heading change to the last
 * pearl are computed on the WGS-84 solution; `should_store()` decides. Pearls live in a
 * fixed-capacity Castle ring buffer (oldest evicted). Periodically, and on suspend/shutdown,
 * the list is copied to a persist buffer and written as CSV by a worker_pool job, so file I/O
 * never runs on the feature thread in steady state.
 */
#ifndef GNSS_SERVICE_WAYPOINT_LIST_HPP
#define GNSS_SERVICE_WAYPOINT_LIST_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/platform/worker_pool.hpp"
#include "gnss/service/feature.hpp"

#include "castle/dsa/array.hpp"
#include "castle/dsa/array_view.hpp"
#include "castle/dsa/ring_buffer.hpp"
#include "castle/dsa/vector.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"

namespace gnss
{
namespace service
{

/**
 * @brief Service-layer breadcrumb ("pearl") recorder and bounded history ring with async CSV persistence.
 *
 * Evaluates WGS-84 geodesic distance (Vincenty inverse with Haversine fallback) and optional
 * heading change on every valid `data::location` from `source_port`. Serves thread-safe
 * newest-first `get_latest_waypoints()` queries and flushes dirty snapshots to disk via `worker_pool`.
 */
class waypoint_list final
    : public feature<waypoint_list, 16U, static_cast<castle::size_type>(GNSS_CFG_WAYPOINT_LIST_STACK_SIZE)>
{
    friend class feature<waypoint_list, 16U, static_cast<castle::size_type>(GNSS_CFG_WAYPOINT_LIST_STACK_SIZE)>;

public:
    /** @brief Maximum number of waypoints retained in the in-memory ring buffer (`GNSS_CFG_WAYPOINT_CAPACITY`). */
    static constexpr castle::size_type capacity = static_cast<castle::size_type>(GNSS_CFG_WAYPOINT_CAPACITY);

    /**
     * @brief Single recorded breadcrumb ("pearl") entry stored in `waypoint_list`.
     */
    struct waypoint
    {
        /** @brief 1-based monotonic sequence number assigned since service start. */
        uint32_t sequence = 0U;
        /** @brief Monotonic timestamp when the source `location` fix was received [ms]. */
        gnss::milliseconds received_at{0};
        /** @brief Receiver UTC timestamp of the fix. */
        data::utc_timestamp utc{};
        /** @brief Unshifted WGS-84 coordinates used for geodesic distance calculations. */
        data::geo_position wgs84{};
        /** @brief Consumer-facing coordinates (GCJ-02 inside mainland China when enabled, else WGS-84). */
        data::geo_position position{};
        /** @brief Datum tag describing `position`. */
        data::datum coordinate_datum = data::datum::wgs84;
        /** @brief 2-D ground speed at the waypoint [m/s]. */
        data::meters_per_second speed{0.0};
        /** @brief Course / heading of motion at the waypoint [deg]. */
        data::degrees heading{0.0};
        data::meters distance{0.0};      /**< From the previous pearl. */
    };

    /**
     * @brief Constructs the waypoint list feature bound to `config`, `store`, and `workers`.
     *
     * @param config Distance/turn criteria, source port, and CSV persistence settings.
     * @param store Central data store providing `data::location` snapshots and request accounting.
     * @param workers Background thread pool executing asynchronous CSV file writes.
     */
    waypoint_list(const config::waypoint_list_config& config, data::store& store,
                  platform::worker_pool& workers) noexcept;

    /**
     * @brief Subscribes to `data::location` on `config_.source_port` and activates the feature
     *        (or stops its worker thread when disabled).
     *
     * @return `castle::status::ok` on success, or an attachment/thread error code.
     */
    castle::status init() noexcept;

    /**
     * @brief Periodic 10 ms tick hook (runs on `gnss_tick` thread); posts `persist_async()` every `persist_period_ticks`.
     *
     * @param ticks Cumulative system tick counter since `tick_source` started.
     */
    void update(core::tick_count ticks) noexcept;

    /**
     * @brief Returns the total number of pearls recorded since boot (including evicted ones; thread-safe).
     *
     * @return Cumulative recorded count (`0U` when the feature is disabled).
     */
    uint32_t recorded() const noexcept;

    /**
     * @brief Returns the number of pearls currently retained in the ring buffer (`0 .. capacity`, thread-safe).
     *
     * @return Current in-memory waypoint count (`0U` when disabled).
     */
    castle::size_type count() const noexcept;

    /**
     * @brief Copies up to `out.size()` most recent waypoints into `out` in reverse chronological order (`out[0]` is newest).
     *
     * Thread-safe; acquires `chain_lock_` briefly to copy from `chain_`.
     *
     * @param[out] out Caller-owned destination span.
     * @return Number of waypoints written (`min(out.size(), count())`, or `0U` when disabled).
     */
    castle::size_type get_latest_waypoints(castle::dsa::array_view<waypoint> out) const noexcept
    {
        castle::size_type got = 0U;
        static_cast<void>(get_latest_waypoints(out.data(), out.size(), got));
        return got;
    }

    /**
     * @brief Copies up to `max_count` most recent waypoints into raw array `out` (`out[0]` is newest).
     *
     * Thread-safe; increments `resource_id::waypoint_get_latest` for `service::statistic`.
     *
     * @param[out] out Destination buffer pointer (may be `nullptr` only when `max_count == 0U`).
     * @param max_count Maximum number of elements to write into `out`.
     * @param[out] count_out Receives the actual number of waypoints copied.
     * @return `castle::status::ok`, or `castle::status::invalid_argument` when `out == nullptr && max_count != 0U`.
     */
    castle::status get_latest_waypoints(waypoint* out,
                                        castle::size_type max_count,
                                        castle::size_type& count_out) const noexcept;

    /**
     * @brief Populates fixed-capacity vector `out` with up to `min(max_count, MaxCount)` newest waypoints (`out[0]` is newest).
     *
     * Thread-safe; clears `out` before copying under `chain_lock_`.
     *
     * @tparam MaxCount Compile-time capacity of the caller's `castle::dsa::vector`.
     * @param[out] out Destination fixed-capacity vector.
     * @param max_count Optional upper bound on returned elements (defaults to `MaxCount`).
     * @return Number of waypoints pushed into `out` (`0U` when disabled).
     */
    template <castle::size_type MaxCount>
    castle::size_type get_latest_waypoints(castle::dsa::vector<waypoint, MaxCount>& out,
                                           castle::size_type max_count = MaxCount) const noexcept
    {
        out.clear();
        if (!config_.enabled)
        {
            return 0U;
        }
        store_.record_request(data::resource_id::waypoint_get_latest);
        const castle::size_type limit = (max_count < MaxCount) ? max_count : MaxCount;
        if (limit == 0U)
        {
            return 0U;
        }
        castle::sync::scoped_lock guard(chain_lock_);
        const castle::size_type avail = chain_.size();
        const castle::size_type take = (limit < avail) ? limit : avail;
        for (castle::size_type i = 0U; i < take; ++i)
        {
            waypoint item{};
            // Ring buffer indices run oldest (0) -> newest (avail - 1); reverse index yields newest-first order.
            if (chain_.peek(avail - 1U - i, item))
            {
                static_cast<void>(out.push_back(item));
            }
        }
        return out.size();
    }

private:
    /** @brief Feature-thread callback checking whether `source_port` published a new `data::location`. */
    void on_updates(const update_set& changes) noexcept;
    /** @brief Evaluates the latest valid fix on `source_port` and appends a pearl when criteria hold. */
    void on_location_updated() noexcept;
    /** @brief Feature-thread suspend hook flushing dirty pearls synchronously before sleep. */
    void on_suspend() noexcept;
    /** @brief Feature-thread shutdown hook flushing dirty pearls synchronously before exit. */
    void on_shutdown() noexcept;
    /** @brief Tests whether `distance` and `heading_change` satisfy the distance or turn-pearl thresholds. */
    bool should_store(data::meters distance, data::degrees heading_change) const noexcept;
    /** @brief Copies `chain_` into `persist_buffer_` under `chain_lock_` if dirty and persistence is configured. */
    bool snapshot_for_persist() noexcept;
    /** @brief Snapshots dirty pearls and submits `write_file()` to `workers_` if no write is already in flight. */
    void persist_async() noexcept;
    /** @brief Waits for any in-flight worker write to finish, then writes dirty pearls synchronously. */
    void persist_now() noexcept;
    /** @brief Formats `persist_buffer_[0 .. persist_count_ - 1]` as CSV and writes `config_.persist_file`. */
    void write_file() noexcept;

    /** @brief Borrowed configuration node specifying thresholds, source port, and CSV file path. */
    const config::waypoint_list_config& config_;
    /** @brief Shared worker pool executing background CSV file writes. */
    platform::worker_pool& workers_;

    // Feature-thread state.
    /** @brief Fixed-capacity ring buffer storing the most recent `capacity` pearls (oldest evicted). */
    castle::dsa::ring_buffer<waypoint, capacity> chain_{};
    /** @brief Yielding mutex serializing `chain_` updates on the feature thread with external `get_latest_waypoints()` calls. */
    mutable castle::sync::mutex chain_lock_{};
    /** @brief True when new pearls have been pushed since the last CSV snapshot. */
    bool dirty_ = false;

    // Persist buffer: written by the feature thread while idle, read by the worker job.
    /** @brief Staging copy of `chain_` handed to the `worker_pool` CSV writer job. */
    castle::dsa::array<waypoint, capacity> persist_buffer_{};
    /** @brief Number of valid entries populated in `persist_buffer_` for the active write job. */
    castle::size_type persist_count_ = 0U;
    /** @brief Atomic mutual-exclusion flag guarding `persist_buffer_` and `persist_count_` across feature and worker threads. */
    castle::atomic<bool> persist_busy_{false};

    /** @brief Relaxed atomic counter of total pearls recorded since boot. */
    castle::atomic<uint32_t> recorded_{0U};

    // Tick-thread state.
    /** @brief Next cumulative tick index at which `update()` will trigger `persist_async()`. */
    uint32_t next_persist_tick_ = 0U;
};


} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_WAYPOINT_LIST_HPP
