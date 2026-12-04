/**
 * @file diagnostic.hpp
 * @brief Health monitoring and recovery escalation (castle_ext::diag::diagnostic_manager).
 *
 * Inputs (feature thread): `location` (time of the last PVT update, including no-fix PVT) and
 * `hal_status` (time of the last received byte on any port). Every `evaluate_period` the tick
 * posts an evaluation:
 *
 *   silent   = now - max(baseline, last byte)
 *   no_pvt   = now - max(baseline, last PVT update)
 *   stalled  = max(silent, no_pvt)
 *
 *   rule                           condition                 recovery (via worker_pool -> HAL)
 *   no_data      (DTC event)       silent  >= level1_after   -
 *   no_pvt       (DTC event)       no_pvt  >= level1_after   -
 *   recovery_l1  (group)           any_of(no_data, no_pvt)   L1 reopen transport
 *   recovery_l2  (event)           stalled >= level2_after   L2 cold start
 *   recovery_l3  (event)           stalled >= level3_after   L3 RESET_N pulse, only once a valid
 *                                  and receiver_seen         UBX frame arrived since start
 * Each recovery fires once per episode and re-arms when the condition clears. After L3 the
 * baseline moves to "now", so a persisting stall restarts the L1/L2/L3 escalation from zero.
 * Boot rule: until the receiver has delivered one valid UBX frame, RESET_N is never pulsed (a
 * link that never came up is a configuration problem a reset does not fix).
 */
#ifndef GNSS_SERVICE_DIAGNOSTIC_HPP
#define GNSS_SERVICE_DIAGNOSTIC_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/ubx_hal/gnss_hal.hpp"
#include "gnss/platform/worker_pool.hpp"
#include "gnss/service/feature.hpp"

#include "castle_ext/diag/diagnostic_manager.hpp"

namespace gnss
{
namespace service
{

/**
 * @brief Service-layer health monitor detecting UART silence and missing PVT epochs and escalating
 *        L1/L2/L3 HAL recovery actions.
 *
 * Evaluates link health on its own `feature` thread via `castle::diag::diagnostic_manager`,
 * publishes `data::diagnostic_status` into the global store, and offloads recovery requests onto
 * `platform::worker_pool` so diagnostic evaluation never blocks.
 */
class diagnostic final
    : public feature<diagnostic, 16U, static_cast<castle::size_type>(GNSS_CFG_DIAGNOSTIC_STACK_SIZE)>
{
    friend class feature<diagnostic, 16U, static_cast<castle::size_type>(GNSS_CFG_DIAGNOSTIC_STACK_SIZE)>;

public:
    /**
     * @brief Constructs the diagnostic feature bound to its configuration, data store, worker pool, and HAL.
     *
     * @param config Stall thresholds and evaluation period configuration.
     * @param store Central data store providing `location` and `hal_status` and receiving `diagnostic_status`.
     * @param workers Shared thread pool used to dispatch recovery requests asynchronously.
     * @param hal Hardware adaptation layer executing L1/L2/L3 recovery sequences.
     */
    diagnostic(const config::diagnostic_config& config,
               data::store& store,
               platform::worker_pool& workers,
               hal::gnss_hal& hal) noexcept;

    /**
     * @brief Wires recovery callbacks into `manager_`, subscribes to `location` and `hal_status`,
     *        and activates the feature (or stops its thread when disabled).
     *
     * @return `castle::status::ok` on success, or an initialization/attachment error code.
     */
    castle::status init() noexcept;

    /**
     * @brief Periodic 10 ms tick hook (runs on `gnss_tick` thread); posts `evaluate(now)` every `evaluate_period`.
     *
     * @param now Monotonic steady-clock timestamp of the current tick expiration.
     */
    void update(gnss::time_point now) noexcept;

private:
    /** @brief Diagnostic event tag representing `GNSS_NO_DATA` (no UART bytes across enabled ports). */
    struct no_data_tag
    {
    };
    /** @brief Diagnostic event tag representing `GNSS_NO_PVT` (no `NAV-PVT` updates across enabled ports). */
    struct no_pvt_tag
    {
    };
    /** @brief Diagnostic group tag triggering Level-1 UART reopen when either `no_data_tag` or `no_pvt_tag` is active. */
    struct recovery_l1_tag
    {
    };
    /** @brief Diagnostic event tag triggering Level-2 `UBX-CFG-RST` cold start when stalled >= `level2_after`. */
    struct recovery_l2_tag
    {
    };
    /** @brief Diagnostic event tag triggering Level-3 `RESET_N` pulse when stalled >= `level3_after` and `receiver_seen_`. */
    struct recovery_l3_tag
    {
    };

    /** @brief Compile-time Castle diagnostic manager instantiation governing DTC states and recovery triggers. */
    using manager_type = castle::diag::diagnostic_manager<
        castle::diag::diagnostic_event<no_data_tag, castle::diag::immediate>,
        castle::diag::diagnostic_event<no_pvt_tag, castle::diag::immediate>,
        castle::diag::diagnostic_event<recovery_l2_tag, castle::diag::immediate>,
        castle::diag::diagnostic_event<recovery_l3_tag, castle::diag::immediate>,
        castle::diag::diagnostic_group<recovery_l1_tag,
                                       castle::diag::any_of<castle::diag::active<no_data_tag>,
                                                            castle::diag::active<no_pvt_tag>>>>;

    /**
     * @brief Non-allocating callable adapter binding a `recovery_level` to `diagnostic::dispatch_recovery()`.
     */
    struct recovery_action
    {
        diagnostic* owner;     /**< Owning `diagnostic` feature instance. */
        recovery_level level;  /**< Recovery escalation level triggered by this slot. */

        /** @brief Invokes `owner->dispatch_recovery(level)` when `manager_` activates the associated rule. */
        void operator()() noexcept
        {
            owner->dispatch_recovery(level);
        }
    };

    /** @brief Feature-thread update handler harvesting `last_pvt_`, `last_rx_`, replay state, and `receiver_seen_`. */
    void on_updates(const update_set& changes) noexcept;
    /** @brief Feature-thread suspend hook pausing `manager_` rule timers. */
    void on_suspend() noexcept;
    /** @brief Feature-thread resume hook rebasing `baseline_` to `monotonic_now()` and resuming `manager_`. */
    void on_resume() noexcept;
    /** @brief Evaluates silence/PVT stall durations against L1/L2/L3 rules and publishes `diagnostic_status`. */
    void evaluate(gnss::time_point now) noexcept;
    /** @brief Submits `hal_.request_recovery(level)` onto `workers_` and rebases `baseline_` after L3 reset. */
    void dispatch_recovery(recovery_level level) noexcept;
    /** @brief Stamps and publishes `status_` into the global `data::store` pool. */
    void publish_status(gnss::milliseconds now) noexcept;

    /** @brief Diagnostic threshold and period configuration node. */
    const config::diagnostic_config& config_;
    /** @brief Shared background worker pool for asynchronous HAL recovery submission. */
    platform::worker_pool& workers_;
    /** @brief Target HAL orchestrator executing requested recovery levels. */
    hal::gnss_hal& hal_;

    // Feature-thread state.
    /** @brief Stateful DTC and recovery rule engine. */
    manager_type manager_{};
    /** @brief Bound Level-1 (`reopen_transport`) callback object registered with `manager_`. */
    recovery_action level1_{this, recovery_level::reopen_transport};
    /** @brief Bound Level-2 (`cold_start`) callback object registered with `manager_`. */
    recovery_action level2_{this, recovery_level::cold_start};
    /** @brief Bound Level-3 (`hardware_reset`) callback object registered with `manager_`. */
    recovery_action level3_{this, recovery_level::hardware_reset};
    /** @brief Floor timestamp (`start()`, `resume()`, mode switch, or post-L3 reset) bounding stall age [ms]. */
    gnss::milliseconds baseline_{0};
    /** @brief Latest `port_status::last_rx` timestamp observed across enabled ports [ms]. */
    gnss::milliseconds last_rx_{0};
    /** @brief Latest `location::received_at` timestamp observed across enabled ports [ms]. */
    gnss::milliseconds last_pvt_{0};
    /** @brief Most recently computed `max(silent_for, no_pvt_for)` stall duration [ms]. */
    gnss::milliseconds stalled_for_{0};
    /** @brief Monotonic timestamp when `status_` was last published to `store_` [ms]. */
    gnss::milliseconds last_publish_{0};
    /** @brief Last observed `hal_status::mode_generation` used to reset `baseline_` on live/replay switches. */
    uint32_t last_mode_generation_ = 0U;
    /** @brief Cached `hal_status::replaying` flag suppressing L2/L3 hardware resets during replay. */
    bool replaying_ = false;
    /** @brief Cached `hal_status::replay_finished` flag suppressing L1 DTCs after non-looping replay EOF. */
    bool replay_finished_ = false;
    /** @brief True once at least one valid UBX frame arrived since boot (unlocks L3 `RESET_N` pulsing). */
    bool receiver_seen_ = false;    // a valid UBX frame arrived since start (ends the boot phase)
    /** @brief Deduplicates the boot-phase warning logged when L3 is held due to `!receiver_seen_`. */
    bool reset_hold_logged_ = false;
    /** @brief Working copy of the published `data::diagnostic_status` record. */
    data::diagnostic_status status_{};

    // Tick-thread state.
    /** @brief Next monotonic timestamp at which `update()` should post `evaluate()` [ms]. */
    gnss::milliseconds next_evaluation_{0};
};

} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_DIAGNOSTIC_HPP
