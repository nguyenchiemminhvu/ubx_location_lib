/**
 * @file gnss_hal.hpp
 * @brief Hardware adaptation layer orchestrator for u-blox receivers.
 *
 * Owns (object-graph `owns<>`) the controller, both port receivers and the reset line, and:
 * - kicks the boot-time configuration synchronization;
 * - executes recovery requests as castle::patterns::action_sequence chains driven by the tick:
 *   L1 reopen transport; L2 CFG-RST cold start, boot settle, re-sync;
 *   L3 RESET_N assert, pulse delay, release, boot settle, reopen, re-sync;
 * - publishes `data::hal_status` (single writer: the tick thread).
 *
 * request_recovery() is thread-safe and lock-free; everything else in the recovery path runs on
 * the tick thread, so no step can block a receiver or a feature thread.
 */
#ifndef GNSS_HAL_GNSS_HAL_HPP
#define GNSS_HAL_GNSS_HAL_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/data/store.hpp"
#include "gnss/ubx_hal/gnss_transport.hpp"
#include "gnss/ubx_hal/port_receiver.hpp"
#include "gnss/ubx_hal/recorder.hpp"
#include "gnss/ubx_hal/reset_line.hpp"
#include "gnss/ubx_hal/ubx_controller.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle/patterns/action_sequence.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"

#include <stdint.h>

namespace gnss
{
namespace hal
{

/**
 * @brief Top-level u-blox Hardware Adaptation Layer (HAL) orchestrator component.
 *
 * Coordinates boot/resume configuration synchronization, executes tick-driven L1/L2/L3 recovery
 * `action_sequence`s, exposes runtime `.rec` recording and replay transitions, forwards external
 * commands (`restart_receiver`, `query_datum`, `submit_dead_reckoning_input`), and periodically
 * publishes global `data::hal_status`.
 */
class gnss_hal final : public core::component<gnss_hal>
{
public:
    /**
     * @brief Constructs the HAL orchestrator wired to its configuration, store, transport, and owned sub-components.
     *
     * @param config Recovery timings, chip-control gate, and status publication period.
     * @param store Central data store receiving `hal_status` and `dead_reckoning_input`.
     * @param transport Hardware UART and replay-mode transport component.
     * @param record Lock-free raw UART `.rec` stream recorder.
     * @param controller Single-threaded UBX configuration and command controller.
     * @param main_port Primary control/data port receiver (`Port 0`).
     * @param aux_port Auxiliary data port receiver (`Port 1`).
     * @param reset Hardware `RESET_N` GPIO driver for Level-3 recovery.
     */
    gnss_hal(const config::recovery_config& config,
             data::store& store,
             gnss_transport& transport,
             recorder& record,
             ubx_controller& controller,
             port_receiver<0U>& main_port,
             port_receiver<1U>& aux_port,
             reset_line& reset) noexcept;

    /**
     * @brief Activates lifecycle, publishes initial `hal_status`, and kicks off boot-time UBX config sync.
     *
     * @return `castle::status::ok` on success, or `controller_.start_config_sync()` failure status.
     */
    castle::status init() noexcept;
    /**
     * @brief Periodic 10 ms tick hook (runs on `gnss_tick` thread); advances recovery sequences and
     *        publishes `data::hal_status` every `config_.status_period`.
     *
     * @param delta Elapsed monotonic duration since the previous tick [ms].
     */
    void update(milliseconds delta) noexcept;
    /**
     * @brief Clears pending recovery requests and flags any running recovery sequence for cancellation.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Transitions back to `active` after `suspend()` and triggers `controller_.start_config_sync()`
     *        to restore volatile receiver RAM settings.
     *
     * @return `castle::status::ok` on success, or queue error status.
     */
    castle::status resume() noexcept;
    /**
     * @brief Transitions to `stopped` and clears pending recovery requests.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Submits an escalating recovery request from any thread (lock-free atomic max coalescing).
     *
     * If a recovery sequence is already running, the highest requested `level` is retained in
     * `pending_level_` and launched on the next tick after the current sequence completes.
     *
     * @param level Desired recovery action (`reopen_transport`, `cold_start`, or `hardware_reset`).
     * @return `ok` if accepted, `invalid_state` if HAL is not active, or `unsupported` during replay
     *         or when required chip-control / `RESET_N` capabilities are disabled.
     */
    castle::status request_recovery(recovery_level level) noexcept;

    /**
     * @brief Returns whether outbound receiver commands and L2/L3 chip-reset recovery are enabled
     *        across `recovery_config`, `transport_config`, and `ubx_controller`.
     *
     * @return `true` when chip control is permitted; `false` otherwise.
     */
    bool chip_control_enabled() const noexcept;

    /**
     * @brief Issues an asynchronous `UBX-CFG-RST` receiver restart (`hot`, `warm`, or `cold`) via `ubx_controller`.
     *
     * @param kind Desired BBR reset scope.
     * @return `ok` if queued, `unsupported` when chip control or Port 0 is disabled, or queue error.
     */
    castle::status restart_receiver(restart_kind kind) noexcept;

    /**
     * @brief Polls receiver ellipsoid datum keys (`CFG-NAVSPG-USRDAT*`) so `data::datum_info` is published.
     *
     * @return `ok` if queued, `unsupported` when chip control or Port 0 is disabled, or queue error.
     */
    castle::status query_datum() noexcept;

    /**
     * @brief Stamps, publishes to `store` (`Port 0`), and transmits external sensor measurements (`UBX-ESF-MEAS`).
     *
     * @param input Batch of external wheel-tick / gyro / accelerometer / speed measurements.
     * @return `ok` on dispatch, `unsupported` when chip control or Port 0 is disabled, or `invalid_state`.
     */
    castle::status submit_dead_reckoning_input(const data::dead_reckoning_input& input) noexcept;

    /**
     * @brief Queues a general `UBX-CFG-VALSET` configuration batch onto `ubx_controller` (any thread).
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param layers Target UBX storage layer bitmask (`0x01` RAM, `0x02` BBR, `0x04` Flash).
     * @param on_complete Optional asynchronous completion callback invoked once acknowledged or failed.
     * @return `ok` if queued, `unsupported` when chip control/Port 0 is disabled or replaying, or error status.
     */
    castle::status send_valset(castle::dsa::array_view<const ubx_controller::config_entry> entries,
                               uint8_t layers,
                               ubx_controller::valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a general `UBX-CFG-VALSET` batch using `controller_config::valset_layers` (any thread).
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(castle::dsa::array_view<const ubx_controller::config_entry> entries,
                               ubx_controller::valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a pre-built `UBX-CFG-VALSET` message onto `ubx_controller` (any thread).
     *
     * @param message Castle `cfg_valset<>` message.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(const ubx_controller::valset_message& message,
                               ubx_controller::valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a single-key `UBX-CFG-VALSET` update to explicit `layers` (any thread).
     *
     * @param key_id 32-bit u-blox configuration key identifier.
     * @param value Desired configuration value.
     * @param layers Target UBX storage layer bitmask.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(uint32_t key_id,
                               ubx_controller::config_value value,
                               uint8_t layers,
                               ubx_controller::valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a single-key `UBX-CFG-VALSET` update using `controller_config::valset_layers` (any thread).
     *
     * @param key_id 32-bit u-blox configuration key identifier.
     * @param value Desired configuration value.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(uint32_t key_id,
                               ubx_controller::config_value value,
                               ubx_controller::valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Transmits a `UBX-CFG-VALSET` batch and blocks up to `timeout` awaiting `ACK-ACK` / `ACK-NAK`.
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param layers Target UBX storage layer bitmask.
     * @param timeout Maximum monotonic wait duration.
     * @return `ok` on `ACK-ACK`, `invalid_config` on `ACK-NAK`, `time_out`, or error status.
     */
    castle::status send_valset_sync(castle::dsa::array_view<const ubx_controller::config_entry> entries,
                                    uint8_t layers,
                                    gnss::milliseconds timeout = gnss::milliseconds(2500)) noexcept;

    /**
     * @brief Transmits a `UBX-CFG-VALSET` batch using `controller_config::valset_layers` and blocks for ACK/NAK.
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param timeout Maximum monotonic wait duration.
     * @return `ok` on `ACK-ACK`, `invalid_config` on `ACK-NAK`, `time_out`, or error status.
     */
    castle::status send_valset_sync(castle::dsa::array_view<const ubx_controller::config_entry> entries,
                                    gnss::milliseconds timeout = gnss::milliseconds(2500)) noexcept;

    /**
     * @brief Starts runtime raw UART recording to `<transport_config::record_prefix>.port<N>.rec` without
     *        interrupting live reception (thread-safe).
     *
     * @return `ok` if queued, `unsupported` if recording disabled, or `invalid_state` if stopped/replaying.
     */
    castle::status enable_recording() noexcept;

    /**
     * @brief Starts runtime raw UART recording to `<prefix>.port<N>.rec` without interrupting live reception.
     *
     * @param prefix Destination file path prefix.
     * @return `ok` if queued, `unsupported` if disabled, `invalid_argument` if empty, or `invalid_state`.
     */
    castle::status enable_recording(const config::path_string& prefix) noexcept;

    /**
     * @brief Asynchronously flushes and closes active `.rec` capture files (thread-safe).
     *
     * @return `ok` if queued, `unsupported` if recording disabled, or `invalid_state` if stopped.
     */
    castle::status disable_recording() noexcept;

    /**
     * @brief Returns whether `recorder_` is currently capturing raw UART streams (thread-safe).
     *
     * @return `true` while recording; `false` otherwise.
     */
    bool recording() const noexcept;

    /** @brief Alias for `enable_recording()` using the configured default `record_prefix`. */
    castle::status start_recording() noexcept;
    /** @brief Alias for `enable_recording(prefix)`. */
    castle::status start_recording(const config::path_string& prefix) noexcept;
    /** @brief Alias for `disable_recording()`. */
    castle::status stop_recording() noexcept;

    /**
     * @brief Switches HAL into `.rec` replay mode using default `transport_config` replay parameters.
     *
     * @return `ok` on clean transition, `unsupported`, `not_found`, `invalid_argument`, or `invalid_state`.
     */
    castle::status enable_replay() noexcept;

    /**
     * @brief Gracefully stops live UART sessions, config sync, recovery, and recording, then restarts
     *        `port_receiver`s in `.rec` file replay mode (serialized by `mode_lock_`).
     *
     * @param prefix `.rec` file prefix (`<prefix>.port<N>.rec`) or direct file path.
     * @param bytes_per_second Optional throughput limit in B/s (`0U` = unthrottled `max_bandwidth`).
     * @param loop `true` to rewind and repeat continuously at end-of-file.
     * @return `ok` on success, `not_found` if no readable `.rec` file exists, `unsupported`, or error status.
     */
    castle::status enable_replay(const config::path_string& prefix,
                                 uint32_t bytes_per_second = 0U,
                                 bool loop = false) noexcept;

    /**
     * @brief Stops `.rec` replay sessions, re-validates hardware UARTs, restarts live `port_receiver`
     *        loops, and kicks off `ubx_controller::start_config_sync()` (serialized by `mode_lock_`).
     *
     * @return `ok` on clean return to live UART mode, `unsupported` if replay disabled, or error status.
     */
    castle::status disable_replay() noexcept;

    /**
     * @brief Returns whether HAL transport is currently operating in `.rec` replay mode (thread-safe).
     *
     * @return `true` during replay; `false` in live hardware UART mode.
     */
    bool replaying() const noexcept;
private:
    /** @brief Builds and starts the tick-driven `recovery_` `action_sequence` for `level` (L3 falls back to L2 if `RESET_N` is absent). */
    void start_recovery(recovery_level level) noexcept;
    /** @brief Marks the current recovery sequence finished and clears `recovery_active_`. */
    void complete_recovery() noexcept;
    /** @brief Requests both `main_port_` and `aux_port_` to close and reopen their UART descriptors. */
    void reopen_ports() noexcept;
    /** @brief Collects port, sync, recovery, and record/replay state and publishes global `data::hal_status`. */
    void publish_status() noexcept;

    /** @brief Borrowed recovery and status-period configuration node. */
    const config::recovery_config& config_;
    /** @brief Central data store receiving `hal_status` and submitted `dead_reckoning_input`. */
    data::store& store_;
    /** @brief Hardware UART and replay transport component. */
    gnss_transport& transport_;
    /** @brief Raw `.rec` stream recorder component. */
    recorder& recorder_;
    /** @brief Owned UBX configuration and command controller. */
    ubx_controller& controller_;
    /** @brief Owned Port 0 (control + data) receiver loop component. */
    port_receiver<0U>& main_port_;
    /** @brief Owned Port 1 (auxiliary data) receiver loop component. */
    port_receiver<1U>& aux_port_;
    /** @brief Owned hardware `RESET_N` GPIO component. */
    reset_line& reset_;

    // Tick-thread state.
    /** @brief Tick-driven multi-step recovery sequence (`action_sequence<8U>`). */
    castle::patterns::action_sequence<8U> recovery_{};
    /** @brief Recovery level currently executing inside `recovery_` (`none` when idle). */
    recovery_level running_level_ = recovery_level::none;
    /** @brief Elapsed tick duration since the last `publish_status()` call [ms]. */
    milliseconds status_elapsed_{0};

    // Cross-thread state.
    /** @brief Yielding mutex serializing runtime `enable_*` / `disable_*` recording and replay transitions. */
    castle::sync::mutex mode_lock_{};
    /** @brief Highest pending `recovery_level` queued via lock-free CAS while idle or busy. */
    castle::atomic<uint8_t> pending_level_{0U};
    /** @brief Requests `update()` on the tick thread to abort an in-progress `recovery_` sequence. */
    castle::atomic<bool> cancel_requested_{false};
    /** @brief Atomic flag true while `recovery_` is actively executing. */
    castle::atomic<bool> recovery_active_{false};
    /** @brief Atomic encoded `recovery_level` of the most recently started recovery sequence. */
    castle::atomic<uint8_t> last_level_{0U};
    /** @brief Monotonic generation counter bumped on every live <-> replay transition. */
    castle::atomic<uint32_t> mode_generation_{0U};
    /** @brief Per-`recovery_level` execution counters exported in `data::hal_status::recovery_count`. */
    castle::dsa::array<castle::atomic<uint32_t>, 4U> recovery_count_{};
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_GNSS_HAL_HPP
