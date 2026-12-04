/**
 * @file ubx_controller.hpp
 * @brief Control plane of the receiver: configuration synchronization and restart commands.
 *
 * Owns a Castle event_handler thread; every state change happens on that thread, so the
 * controller needs no locks. Inputs arrive from three contexts:
 * - commands (start_config_sync, restart) from any thread are posted to the controller thread;
 * - ACK/NAK and CFG-VALGET responses from the control-port receiver thread (ACKs are posted,
 *   VALGET responses are handed over through a lock-free castle_ext::data::data_slot mailbox);
 * - time from the tick thread (update(delta)), coalesced into one pending advance event.
 *
 * Configuration synchronization is a castle::patterns::action_sequence per chunk of at most 64
 * keys: settle delay, CFG-VALGET, response window, diff + CFG-VALSET of the differing keys only,
 * acknowledgement window, verify. A failed attempt is retried by posting a delayed event.
 */
#ifndef GNSS_HAL_UBX_CONTROLLER_HPP
#define GNSS_HAL_UBX_CONTROLLER_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/data/types.hpp"
#include "gnss/ubx_hal/gnss_transport.hpp"
#include "gnss/ubx_hal/ubx_config_file.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle/callbacks/function.hpp"
#include "castle/dsa/array_view.hpp"
#include "castle/events/event_handler.hpp"
#include "castle/patterns/action_sequence.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"
#include "castle_ext/data/data_slot.hpp"
#include "castle_ext/protocols/ubx/messages/cfg_valget.hpp"
#include "castle_ext/protocols/ubx/messages/cfg_valset.hpp"
#include "castle_ext/protocols/ubx/ubx.hpp"

#include <stdint.h>

namespace gnss
{
namespace hal
{

/**
 * @brief Receiver navigation reset modes mapped to `UBX-CFG-RST` battery-backed RAM (`navBbrMask`) presets.
 */
enum class restart_kind : uint8_t
{
    /** @brief Hot start (`0x0000`): retains ephemeris, almanac, position, time, and clock drift. */
    hot,
    /** @brief Warm start (`0x0001`): clears ephemeris; retains almanac, coarse position, and time. */
    warm,
    /** @brief Cold start (`0xFFFF`): clears all navigation BBR data for a full sky-search reacquisition. */
    cold
};

/**
 * @brief Single-threaded UBX control-plane component managing chunked config sync and outbound commands.
 *
 * Serializes all state mutations onto its dedicated `gnss_ctrl` `sized_event_handler` thread,
 * driving multi-step `CFG-VALGET` / diff / `CFG-VALSET` / `ACK` verification via a 6-step
 * `castle::patterns::action_sequence`.
 */
class ubx_controller final
    : public core::component<ubx_controller>,
      private castle::events::sized_event_handler<16U, static_cast<castle::size_type>(GNSS_CFG_CONTROLLER_STACK_SIZE)>
{
    /** @brief Underlying Castle event-handler worker thread (`gnss_ctrl`). */
    using handler_type =
        castle::events::sized_event_handler<16U, static_cast<castle::size_type>(GNSS_CFG_CONTROLLER_STACK_SIZE)>;

public:
    /** @brief Decoded `UBX-CFG-VALGET` response frame type delivered from `ubx_stream<0>`. */
    using valget_response = castle::protocols::ubx::messages::cfg_valget<>;
    /** @brief Single `(key_id, config_value)` item encoded by `UBX-CFG-VALSET`. */
    using config_entry = castle::protocols::ubx::config::config_entry;
    /** @brief Width-agnostic 64-bit UBX configuration value wrapper. */
    using config_value = castle::protocols::ubx::config::config_value;
    /** @brief Version-0 immediate `UBX-CFG-VALSET` message (`<= 64` entries). */
    using valset_message = castle::protocols::ubx::messages::cfg_valset<>;
    /** @brief Optional asynchronous completion callback invoked on `gnss_ctrl` with final ACK/timeout status. */
    using valset_callback = castle::callbacks::function<void(castle::status), 32U>;
    /** @brief Maximum queued `UBX-CFG-VALSET` transaction chunks (`64` keys each). */
    static constexpr castle::size_type valset_queue_capacity =
        static_cast<castle::size_type>(GNSS_CFG_VALSET_QUEUE_CAPACITY);

    /**
     * @brief Constructs the controller bound to `config` and `transport`.
     *
     * @param config Controller configuration (INI path, VALSET layers, timeouts, `force_write`).
     * @param transport Hardware UART transport used to transmit UBX frames on `control_port`.
     */
    ubx_controller(const config::controller_config& config, gnss_transport& transport) noexcept;

    /**
     * @brief Builds the chunk synchronization `action_sequence` and activates `gnss_ctrl`
     *        (or stops its worker thread when `config_.enabled` is false).
     *
     * @return `castle::status::ok` on success, or sequence/thread initialization error.
     */
    castle::status init() noexcept;
    /**
     * @brief Periodic 10 ms tick hook (runs on `gnss_tick` thread); coalesces `delta` into one `advance()` event.
     *
     * @param delta Elapsed monotonic duration since the previous tick [ms].
     */
    void update(gnss::milliseconds delta) noexcept;
    /**
     * @brief Posts `abort_sync()` to cancel any running or delayed config sync when entering `suspended`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Marks the controller active again after `suspend()` (`gnss_hal` triggers re-sync).
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Stops sequence advancement and joins the `gnss_ctrl` worker thread (discarding delayed retries).
     *
     * @return Result of joining the `gnss_ctrl` event-handler thread.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Returns whether outbound chip control is enabled in `controller_config`.
     *
     * @return `true` when `config_.enabled` is true; `false` otherwise.
     */
    bool enabled() const noexcept;

    /**
     * @brief Posts a request to start (or restart) chunked UBX configuration synchronization (any thread).
     *
     * Bumps `sync_epoch_` to invalidate stale delayed retries before invoking `begin_sync()`.
     *
     * @return `ok` if queued (or no-op when disabled), or `event_handler` queue error.
     */
    castle::status start_config_sync() noexcept;

    /**
     * @brief Synchronously aborts any running or delayed configuration synchronization up to `timeout`.
     *
     * @param timeout Maximum monotonic wait duration for `gnss_ctrl` to acknowledge cancellation.
     * @return `ok` when aborted within `timeout`, `time_out`, or queue post error.
     */
    castle::status cancel_config_sync(gnss::milliseconds timeout = gnss::milliseconds(1000)) noexcept;

    /**
     * @brief Queues a `UBX-CFG-RST` navigation reset (`hot`, `warm`, or `cold`) on `gnss_ctrl` (any thread).
     *
     * @param kind Desired BBR reset scope.
     * @return `ok` if queued, `unsupported` when chip control is disabled, or queue error status.
     */
    castle::status restart_receiver(restart_kind kind) noexcept;

    /**
     * @brief Queues a `UBX-CFG-VALGET` poll of `CFG-NAVSPG-USRDAT*` keys so `ubx_stream<0>` publishes `datum_info`.
     *
     * @return `ok` if queued, `unsupported` when chip control is disabled, or queue error status.
     */
    castle::status query_datum() noexcept;

    /**
     * @brief Encodes `input` into a `UBX-ESF-MEAS` frame and transmits it on `control_port` (caller thread).
     *
     * Transmits directly via thread-safe `gnss_transport::write()` without waiting on the `gnss_ctrl`
     * event queue so high-rate wheel-tick / IMU time tags incur minimal latency.
     *
     * @param input External dead-reckoning sensor measurement batch.
     * @return `ok` if active and dispatched, `unsupported` if disabled, or `invalid_state` if not active.
     */
    castle::status send_dead_reckoning_input(const data::dead_reckoning_input& input) noexcept;

    /**
     * @brief Queues a general `UBX-CFG-VALSET` configuration update for `entries` onto `gnss_ctrl` (any thread).
     *
     * Validates key size codes, masks values to their wire byte widths, deduplicates repeated keys
     * (last value wins), splits batches larger than 64 keys into an atomic version-1 transaction
     * (`start` / `ongoing` / `apply`), serializes transmission after any active boot/resume sync,
     * and verifies `UBX-ACK-ACK` / `UBX-ACK-NAK`.
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param layers Target UBX storage layer bitmask (`0x01` RAM, `0x02` BBR, `0x04` Flash).
     * @param on_complete Optional completion callback receiving `ok`, `invalid_config` (`ACK-NAK`), `time_out`, or error.
     * @return `ok` if accepted into the controller queue, `invalid_argument`, `full`, `unsupported`, or `invalid_state`.
     */
    castle::status send_valset(castle::dsa::array_view<const config_entry> entries,
                               uint8_t layers,
                               valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a general `UBX-CFG-VALSET` update using `controller_config::valset_layers` (any thread).
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(castle::dsa::array_view<const config_entry> entries,
                               valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a pre-populated `UBX-CFG-VALSET` message onto `gnss_ctrl` (any thread).
     *
     * @param message Castle `cfg_valset<>` message carrying `layers` and `entries`.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(const valset_message& message,
                               valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a single-key `UBX-CFG-VALSET` update for `(key_id, value)` to explicit `layers` (any thread).
     *
     * @param key_id 32-bit u-blox configuration key identifier.
     * @param value Desired configuration value (masked automatically to `value_byte_size(key_id)`).
     * @param layers Target UBX storage layer bitmask (`0x01` RAM, `0x02` BBR, `0x04` Flash).
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(uint32_t key_id,
                               config_value value,
                               uint8_t layers,
                               valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Queues a single-key `UBX-CFG-VALSET` update using `controller_config::valset_layers` (any thread).
     *
     * @param key_id 32-bit u-blox configuration key identifier.
     * @param value Desired configuration value.
     * @param on_complete Optional completion callback.
     * @return `ok` if queued, or validation / state / capacity error status.
     */
    castle::status send_valset(uint32_t key_id,
                               config_value value,
                               valset_callback on_complete = nullptr) noexcept;

    /**
     * @brief Sends a `UBX-CFG-VALSET` update and waits synchronously up to `timeout` for `ACK-ACK` / `ACK-NAK`.
     *
     * Must not be called from `gnss_ctrl` or `port_receiver<0>`.
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param layers Target UBX storage layer bitmask (`0x01` RAM, `0x02` BBR, `0x04` Flash).
     * @param timeout Maximum wait duration for queue drain and receiver acknowledgement.
     * @return `ok` on `ACK-ACK`, `invalid_config` on `ACK-NAK`, `time_out`, or validation/state error.
     */
    castle::status send_valset_sync(castle::dsa::array_view<const config_entry> entries,
                                    uint8_t layers,
                                    gnss::milliseconds timeout = gnss::milliseconds(2500)) noexcept;

    /**
     * @brief Sends a `UBX-CFG-VALSET` update using `controller_config::valset_layers` and waits for ACK/NAK.
     *
     * @param entries Non-empty span of `(key_id, value)` pairs to write.
     * @param timeout Maximum wait duration.
     * @return `ok` on `ACK-ACK`, `invalid_config` on `ACK-NAK`, `time_out`, or validation/state error.
     */
    castle::status send_valset_sync(castle::dsa::array_view<const config_entry> entries,
                                    gnss::milliseconds timeout = gnss::milliseconds(2500)) noexcept;

    /**
     * @brief Delivers a decoded `UBX-ACK-ACK` or `UBX-ACK-NAK` from `ubx_stream<0>` to `gnss_ctrl`.
     *
     * @param acked_class UBX class ID of the acknowledged command.
     * @param acked_id UBX message ID of the acknowledged command.
     * @param accepted `true` for `ACK-ACK`, `false` for `ACK-NAK`.
     */
    void on_acknowledge(uint8_t acked_class, uint8_t acked_id, bool accepted) noexcept;

    /**
     * @brief Publishes a decoded `UBX-CFG-VALGET` response from `ubx_stream<0>` into `valget_mailbox_`.
     *
     * @param response Decoded `CFG-VALGET` message payload.
     */
    void on_valget(const valget_response& response) noexcept;

    /** @brief Returns the current configuration synchronization state (thread-safe). */
    data::sync_state sync_state() const noexcept;
    /** @brief Returns the cumulative number of synchronization attempts started since boot (thread-safe). */
    uint32_t sync_attempts() const noexcept;
    /** @brief Returns the total number of unique keys loaded from `config_file` (thread-safe). */
    uint16_t config_items() const noexcept;
    /** @brief Returns the number of keys updated via `CFG-VALSET` in the last completed sync (thread-safe). */
    uint16_t config_items_changed() const noexcept;
    /** @brief Returns cumulative runtime `UBX-CFG-VALSET` frames transmitted via `send_valset*()` (thread-safe). */
    uint32_t valset_sent_count() const noexcept;
    /** @brief Returns cumulative runtime `UBX-CFG-VALSET` chunks acknowledged with `ACK-ACK` (thread-safe). */
    uint32_t valset_ack_count() const noexcept;
    /** @brief Returns cumulative runtime `UBX-CFG-VALSET` failures (`ACK-NAK`, timeout, or write error; thread-safe). */
    uint32_t valset_error_count() const noexcept;
private:
    /** @brief Outcome of waiting for `UBX-ACK-ACK` / `UBX-ACK-NAK` on an outbound CFG frame. */
    enum class ack_result : uint8_t
    {
        /** @brief No matching ACK or NAK received yet. */
        none,
        /** @brief Receiver replied with `UBX-ACK-ACK`. */
        accepted,
        /** @brief Receiver replied with `UBX-ACK-NAK`. */
        rejected
    };

    /** @brief Tracks the UBX `(class, id)` of the in-flight request awaiting ACK/NAK. */
    struct pending_request
    {
        /** @brief UBX message class ID awaiting acknowledgement. */
        uint8_t msg_class = 0U;
        /** @brief UBX message ID awaiting acknowledgement. */
        uint8_t msg_id = 0U;
        /** @brief Observed acknowledgement outcome. */
        ack_result result = ack_result::none;
    };

    /** @brief One queued `UBX-CFG-VALSET` chunk (`<= 64` keys) awaiting serialized execution on `gnss_ctrl`. */
    struct valset_slot
    {
        /** @brief Deduplicated, width-masked key/value pairs for this UBX frame. */
        castle::dsa::vector<config_entry, castle::protocols::ubx::messages::CFG_MAX_KEYS> entries{};
        /** @brief Target storage layer bitmask (`RAM | BBR | FLASH`). */
        uint8_t layers = 0U;
        /** @brief True when part of a multi-chunk version-1 atomic UBX transaction. */
        bool use_transaction = false;
        /** @brief Version-1 transaction phase (`start`, `ongoing`, `apply`, or `transactionless`). */
        castle::protocols::ubx::messages::cfg_transaction_action tx_action =
            castle::protocols::ubx::messages::cfg_transaction_action::transactionless;
        /** @brief Monotonic logical batch identifier grouping multi-chunk requests. */
        uint32_t batch_id = 0U;
        /** @brief Completion callback stored on the final chunk of `batch_id`. */
        valset_callback on_complete{nullptr};
    };

    /** @brief In-flight runtime `UBX-CFG-VALSET` chunk currently awaiting `ACK`/`NAK` on `gnss_ctrl`. */
    struct active_valset_state
    {
        /** @brief True while `current` has been transmitted and awaits `ACK`/`NAK` or timeout. */
        bool active = false;
        /** @brief Elapsed monotonic wait time since `current` was transmitted [ms]. */
        gnss::milliseconds elapsed{0};
        /** @brief Active chunk metadata and completion callback. */
        valset_slot current{};
    };

    /** @brief Loads `config_file`, optionally polls `MON-VER`, and starts chunk `0` on `gnss_ctrl`. */
    void begin_sync() noexcept;
    /** @brief Resets per-chunk state and starts `sequence_` for `chunk_index_`. */
    void start_chunk() noexcept;
    /** @brief Drains `pending_elapsed_ms_` into `sequence_.update()` on `gnss_ctrl`. */
    void advance() noexcept;
    /** @brief Advances to the next 64-key chunk, marks `synced` on completion, or schedules a retry on failure. */
    void finish_chunk() noexcept;
    /** @brief Increments `sync_epoch_`, resets `sequence_`, and returns state to `idle`. */
    void abort_sync() noexcept;
    /** @brief Schedules a delayed `begin_sync()` retry gated by `sync_epoch_`. */
    void schedule_retry() noexcept;
    /** @brief Sequence step: polls current RAM values for the active key chunk via `UBX-CFG-VALGET`. */
    void step_request_values() noexcept;
    /** @brief Sequence step: diffs `CFG-VALGET` (or takes all keys when `force_write`) and sends `UBX-CFG-VALSET`. */
    void step_apply_differences() noexcept;
    /** @brief Diff of the CFG-VALGET response against the file; false (after fail()) on error. */
    bool collect_differences(castle::protocols::ubx::messages::cfg_valset<>& update) noexcept;
    /** @brief Sequence step: verifies `UBX-ACK-ACK` arrived for `UBX-CFG-VALSET` when keys were written. */
    void step_verify() noexcept;
    /** @brief Marks the current chunk failed (`failed_ = true`) and logs `reason`. */
    void fail(const char* reason) noexcept;
    /** @brief Matches an incoming ACK/NAK against `pending_` on the `gnss_ctrl` thread. */
    void handle_acknowledge(uint8_t acked_class, uint8_t acked_id, bool accepted) noexcept;
    /** @brief Aborts active sync and transmits a `UBX-CFG-RST` frame for `kind`. */
    void send_restart(restart_kind kind) noexcept;
    /** @brief Encodes and transmits an empty-payload `UBX-MON-VER` poll frame. */
    void send_version_poll() noexcept;
    /** @brief Encodes and transmits a `UBX-CFG-VALGET` poll for the three `CFG-NAVSPG-USRDAT*` keys. */
    void send_datum_poll() noexcept;
    /** @brief Encodes `input` into `UBX-ESF-MEAS` and writes it to `control_port`. */
    void send_esf_meas(const data::dead_reckoning_input& input) noexcept;
    /** @brief Drains queued runtime `CFG-VALSET` chunks on `gnss_ctrl` when `sequence_` is idle. */
    void pump_valset() noexcept;
    /** @brief Completes the in-flight runtime `CFG-VALSET` chunk with `outcome` and advances the queue. */
    void complete_active_valset(castle::status outcome) noexcept;
    /** @brief Discards remaining queued chunks of `batch_id` and invokes its terminal callback with `outcome`. */
    void fail_valset_batch(uint32_t batch_id, valset_callback& callback, castle::status outcome) noexcept;
    /** @brief Cancels in-flight and queued runtime `CFG-VALSET` chunks with `reason`. */
    void abort_all_valsets(castle::status reason) noexcept;
    /** @brief Recomputes `running_` from `sequence_.is_running() || active_valset_.active`. */
    void update_running_flag() noexcept;
    /** @brief Returns the inclusive start index in `desired_` for `chunk_index_`. */
    castle::size_type chunk_begin() const noexcept;
    /** @brief Returns the exclusive end index in `desired_` for `chunk_index_`. */
    castle::size_type chunk_end() const noexcept;
    /** @brief Stores `state` atomically with release ordering. */
    void set_state(data::sync_state state) noexcept;

    /** @brief Serializes UBX `message` into `frame_` and transmits it via `send_frame()`. */
    template <typename Message>
    castle::status send(const Message& message) noexcept;
    /** @brief Logs an optional debug hex preview and writes `frame_[0..size)` to `control_port`. */
    castle::status send_frame(castle::size_type size) noexcept;

    /** @brief Borrowed controller configuration node. */
    const config::controller_config& config_;
    /** @brief Hardware UART transport used for `control_port` writes and state checks. */
    gnss_transport& transport_;

    // Controller-thread state.
    /** @brief 6-step chunked synchronization sequence (`settle -> VALGET -> wait -> VALSET -> wait -> verify`). */
    castle::patterns::action_sequence<6U> sequence_{};
    /** @brief Deduplicated desired key-value entries loaded from `config_.config_file`. */
    ubx_config_file::entries desired_{};
    /** @brief Zero-based index of the 64-key transaction chunk currently running. */
    castle::size_type chunk_index_ = 0U;
    /** @brief Total number of 64-key transaction chunks required to cover `desired_`. */
    castle::size_type chunk_count_ = 0U;
    /** @brief `valget_mailbox_` generation captured prior to sending `CFG-VALGET`. */
    uint32_t valget_generation_ = 0U;
    /** @brief Currently awaited UBX command class/ID and ACK/NAK status. */
    pending_request pending_{};
    /** @brief True when `step_apply_differences()` transmitted a non-empty `CFG-VALSET`. */
    bool valset_sent_ = false;
    /** @brief True when any step of the current chunk encountered an error. */
    bool failed_ = false;
    /** @brief Number of keys written in the current chunk. */
    uint16_t chunk_changed_ = 0U;
    /** @brief Cumulative keys written across completed chunks of the current attempt. */
    uint16_t total_changed_ = 0U;
    /** @brief Monotonic epoch token invalidating obsolete delayed retry callbacks. */
    uint32_t sync_epoch_ = 0U;
    /** @brief Reusable outbound UBX serialization buffer owned by `gnss_ctrl`. */
    castle::dsa::array<uint8_t, 1024U> frame_{};
    /** @brief True when `begin_sync()` arrived while `active_valset_` was awaiting ACK. */
    bool sync_deferred_ = false;
    /** @brief Currently executing runtime `UBX-CFG-VALSET` request state (`gnss_ctrl` thread). */
    active_valset_state active_valset_{};

    // Cross-thread state.
    /** @brief Lock-free single-reader/single-writer slot passing `CFG-VALGET` responses from `ubx_stream<0>`. */
    castle_ext::data::data_slot<valget_response, 1U> valget_mailbox_{};
    /** @brief Atomic flag gating whether `update()` forwards elapsed ticks to `gnss_ctrl`. */
    castle::atomic<bool> running_{false};
    /** @brief Coalescing flag ensuring at most one `advance()` callback is queued at a time. */
    castle::atomic<bool> advance_posted_{false};
    /** @brief Lock-free accumulator of elapsed tick milliseconds awaiting `advance()`. */
    castle::atomic<int64_t> pending_elapsed_ms_{0};
    /** @brief Atomic encoded `data::sync_state` exposed via `sync_state()`. */
    castle::atomic<uint8_t> state_{static_cast<uint8_t>(data::sync_state::idle)};
    /** @brief Relaxed atomic counter of total synchronization attempts. */
    castle::atomic<uint32_t> attempts_{0U};
    /** @brief Relaxed atomic count of desired configuration items. */
    castle::atomic<uint16_t> items_{0U};
    /** @brief Relaxed atomic count of keys changed during the last completed synchronization. */
    castle::atomic<uint16_t> items_changed_{0U};
    /** @brief Monotonic ticket counter incremented by `cancel_config_sync()` callers. */
    castle::atomic<uint32_t> cancel_req_{0U};
    /** @brief Monotonic ticket counter updated once `abort_sync()` finishes on `gnss_ctrl`. */
    castle::atomic<uint32_t> cancel_done_{0U};
    /** @brief Yielding mutex protecting `valset_slots_` circular queue access across threads. */
    castle::sync::mutex valset_lock_{};
    /** @brief Fixed-capacity circular storage of pending runtime `CFG-VALSET` chunks. */
    castle::dsa::array<valset_slot, valset_queue_capacity> valset_slots_{};
    /** @brief Read index of the oldest queued `valset_slot` under `valset_lock_`. */
    castle::size_type valset_head_ = 0U;
    /** @brief Write index of the next free `valset_slot` under `valset_lock_`. */
    castle::size_type valset_tail_ = 0U;
    /** @brief Number of occupied slots in `valset_slots_` under `valset_lock_`. */
    castle::size_type valset_count_ = 0U;
    /** @brief Monotonic batch ID generator under `valset_lock_`. */
    uint32_t next_valset_batch_ = 0U;
    /** @brief Coalescing flag ensuring at most one `pump_valset()` callback is queued on `gnss_ctrl`. */
    castle::atomic<bool> valset_pump_posted_{false};
    /** @brief Relaxed atomic counter of runtime `CFG-VALSET` frames transmitted. */
    castle::atomic<uint32_t> valset_sent_count_{0U};
    /** @brief Relaxed atomic counter of runtime `CFG-VALSET` chunks acknowledged. */
    castle::atomic<uint32_t> valset_ack_count_{0U};
    /** @brief Relaxed atomic counter of runtime `CFG-VALSET` failures. */
    castle::atomic<uint32_t> valset_error_count_{0U};
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_UBX_CONTROLLER_HPP
