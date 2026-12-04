/**
 * @file port_receiver.hpp
 * @brief Receive thread of one UART port (the "ubx_receiver"): open, poll, read, feed parsers.
 *
 * Each enabled port runs one isolated loop on its own Castle event_handler thread with its own
 * UBX and NMEA parser instances, so ports never contend. The loop blocks in poll() and drains up
 * to 4 KiB per read, which keeps up with 2 Mbaud (200 kB/s) without overrunning the driver.
 * The loop is the only code that opens/closes its port: recovery (reopen) and suspend are
 * requests the loop executes on its next wake-up (bounded by transport_config::poll_timeout).
 */
#ifndef GNSS_HAL_PORT_RECEIVER_HPP
#define GNSS_HAL_PORT_RECEIVER_HPP

#include "gnss/core/component.hpp"
#include "gnss/data/types.hpp"
#include "gnss/ubx_hal/gnss_transport.hpp"
#include "gnss/ubx_hal/nmea_stream.hpp"
#include "gnss/ubx_hal/recorder.hpp"
#include "gnss/ubx_hal/ubx_stream.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle/events/event_handler.hpp"
#include "castle/sync/atomic.hpp"

#include <stdint.h>

namespace gnss
{
namespace hal
{

/**
 * @brief Dedicated receive/replay worker component for one GNSS UART port (`gnss_rx0` or `gnss_rx1`).
 *
 * Owns `ubx_stream<Port>` and `nmea_stream<Port>` in `service_graph` and is the sole thread that
 * opens, polls, reads, auto-bauds, and closes hardware UART `Port` (or paces its `.rec` replay
 * file), eliminating reader/parser lock contention across ports.
 *
 * @tparam Port Logical host UART port index (`0 .. max_ports - 1`).
 */
template <port_index Port>
class port_receiver final
    : public core::component<port_receiver<Port>>,
      private castle::events::sized_event_handler<2U, static_cast<castle::size_type>(GNSS_CFG_PORT_RECEIVER_STACK_SIZE)>
{
    /** @brief Single-thread Castle event handler hosting `run()`. */
    using handler_type =
        castle::events::sized_event_handler<2U, static_cast<castle::size_type>(GNSS_CFG_PORT_RECEIVER_STACK_SIZE)>;

public:
    /** @brief Per-`read()` byte buffer size (`GNSS_CFG_READ_CHUNK`: `4096 B` Linux, `512 B` Zephyr). */
    static constexpr castle::size_type read_chunk = static_cast<castle::size_type>(GNSS_CFG_READ_CHUNK);

    /**
     * @brief Constructs the port receiver wired to `transport`, `record`, `ubx`, and `nmea`.
     *
     * @param transport Hardware UART and replay metadata manager.
     * @param record Lock-free raw `.rec` stream recorder.
     * @param ubx Port-scoped UBX framing/decoding pipeline.
     * @param nmea Port-scoped NMEA framing/decoding pipeline.
     */
    port_receiver(gnss_transport& transport, recorder& record, ubx_stream<Port>& ubx, nmea_stream<Port>& nmea) noexcept;

    /**
     * @brief Names the worker thread (`"gnss_rx0"` / `"gnss_rx1"`), activates lifecycle, and calls `start_session()`.
     *
     * @return `castle::status::ok` on success, or thread/queue startup error.
     */
    castle::status init() noexcept;
    /**
     * @brief Requests the receive loop to close its UART (or pause replay) and waits until `idle_` is set.
     *
     * @return `ok` once quiesced, or `time_out` if the loop did not acknowledge within `3 * poll_timeout`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Clears `suspend_requested_` after `suspend()` so the receive loop reopens its UART immediately.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Signals permanent stop, wakes any blocking `wait_readable()`, and joins the receiver thread.
     *
     * @return Result of joining the underlying `event_handler` thread.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Stops the active UART or `.rec` replay loop and waits for it to exit without terminating the thread.
     *
     * Used by `gnss_hal` when switching dynamically between live UART reception and `.rec` replay.
     *
     * @return `ok` once `loop_running_` clears, or `time_out` on deadline expiry.
     */
    castle::status stop_session() noexcept;

    /**
     * @brief Launches a new live UART or `.rec` replay session on the worker thread (or parks `idle_` if disabled).
     *
     * @return `ok` if started/parked, `invalid_state` if stopped or already running, or queue post error.
     */
    castle::status start_session() noexcept;

    /**
     * @brief Returns whether a non-looping `.rec` replay session on `Port` has reached end-of-file (thread-safe).
     *
     * @return `true` after EOF on a non-looping replay; `false` otherwise.
     */
    bool replay_finished() const noexcept;

    /**
     * @brief Requests Level-1 recovery: closes and reopens `Port` on the next loop wake-up (any thread).
     */
    void request_reopen() noexcept;

    /**
     * @brief Snapshots link state, byte/frame/error counters, and active baud rate for `hal_status` (thread-safe).
     *
     * @return Populated `data::port_status` for `Port`.
     */
    data::port_status status() const noexcept;

    /** @brief Worker-thread session entry point dispatching to `run_replay()` or `run_uart()`. */
    void run() noexcept;
    /** @brief Live hardware UART poll, read, auto-baud, and suspend/reopen loop. */
    void run_uart() noexcept;
    /** @brief File-backed `.rec` stream replay loop supporting optional byte-rate pacing and looping. */
    void run_replay() noexcept;
    /** @brief Returns `true` when either `stop_` or `session_stop_` has been requested. */
    bool session_stopped() const noexcept;
    /** @brief Sleeps until `origin + offset` for throttled replay while honoring `suspend_requested_` and stop flags. */
    bool replay_wait(gnss::milliseconds& origin, gnss::milliseconds offset) noexcept;
    /** @brief Opens `Port` if closed and backoff has elapsed, resetting parsers and starting a baud-detect window. */
    bool ensure_open(gnss::milliseconds now) noexcept;
    /** @brief Reads up to `max_reads_per_wakeup` chunks from `Port` per wake-up and hands bytes to `consume()`. */
    void drain() noexcept;
    /** @brief Updates RX counters, logs one-time hex preview, captures to `recorder_`, and feeds `ubx_` + `nmea_`. */
    void consume(castle::size_type received) noexcept;
    /** @brief Closes `Port`, logs `reason`, and schedules `next_open_attempt_` (immediate or `reopen_backoff`). */
    void close_port(const char* reason, bool backoff) noexcept;
    /** @brief Arms a new `baud_detect_window` baseline of `valid_frames()` and `rx_bytes_`. */
    void start_window(gnss::milliseconds now) noexcept;
    /** @brief Evaluates frame validity at the end of `baud_detect_window` and steps auto-baud candidates if needed. */
    void evaluate_link(gnss::milliseconds now) noexcept;
    /** @brief Logs a hex preview of the first bytes received after `(re)open` or baud switch. */
    void log_preview(castle::size_type received) noexcept;
    /** @brief Returns `ubx_.frames() + nmea_.verified()` (noise-immune frame counter for auto-baud). */
    uint32_t valid_frames() const noexcept;
    /** @brief Maps auto-baud candidate `index` (`0` = configured rate, `1..8` = fallback table) to bps. */
    uint32_t candidate_baud(castle::size_type index) const noexcept;
    /** @brief Computes the next deduplicated auto-baud candidate index (retrying `0` first after a verified link). */
    castle::size_type next_candidate() const noexcept;

    /** @brief Hardware UART and replay transport manager. */
    gnss_transport& transport_;
    /** @brief Raw `.rec` stream capture sink. */
    recorder& recorder_;
    /** @brief Owned port-scoped UBX parser/decoder stream. */
    ubx_stream<Port>& ubx_;
    /** @brief Owned port-scoped NMEA parser/decoder stream. */
    nmea_stream<Port>& nmea_;

    // Receiver-thread state.
    /** @brief Per-read staging buffer owned exclusively by the `gnss_rx<Port>` thread. */
    castle::dsa::array<uint8_t, read_chunk> buffer_{};
    /** @brief Earliest monotonic timestamp at which `ensure_open()` may retry `transport_.open()` [ms]. */
    gnss::milliseconds next_open_attempt_{0};
    /** @brief Consecutive failed `open()` attempts in the current outage (throttles warning logs). */
    uint32_t failure_streak_ = 0U;
    /** @brief True after `log_preview()` emitted the initial byte preview for the current open/baud epoch. */
    bool first_data_logged_ = false;

    // Baud-rate detection (receiver thread): index 0 is the configured rate.
    /** @brief Current index in the auto-baud candidate table (`0` = configured baud rate). */
    castle::size_type baud_index_ = 0U;
    /** @brief Monotonic timestamp when the active auto-baud observation window ends [ms]. */
    gnss::milliseconds window_end_{0};
    /** @brief `valid_frames()` baseline recorded at the start of the observation window. */
    uint32_t window_valid_start_ = 0U;
    /** @brief `rx_bytes_` baseline recorded at the start of the observation window. */
    uint64_t window_bytes_start_ = 0U;
    /** @brief True once at least one valid UBX or checksummed NMEA frame arrived at the current baud rate. */
    bool link_valid_ = false;
    /** @brief Suppresses repeated baud-mismatch warnings when `auto_baud` is disabled. */
    bool mismatch_reported_ = false;   // auto-baud off: line-speed warning given for this bad period

    // Cross-thread state.
    /** @brief Permanent shutdown flag set by `shutdown()`. */
    castle::atomic<bool> stop_{false};
    /** @brief Session termination flag set by `stop_session()` and `shutdown()`. */
    castle::atomic<bool> session_stop_{false};
    /** @brief Cooperative suspend flag set by `suspend()` and cleared by `resume()`. */
    castle::atomic<bool> suspend_requested_{false};
    /** @brief True once the worker thread has closed its UART (or paused replay) during `suspend()` or when disabled. */
    castle::atomic<bool> idle_{false};
    /** @brief True while `run()` is executing on the worker thread. */
    castle::atomic<bool> loop_running_{false};
    /** @brief Level-1 reopen request flag consumed by `run_uart()`. */
    castle::atomic<bool> reopen_requested_{false};
    /** @brief Cumulative raw bytes received on `Port` across UART and replay sessions. */
    castle::atomic<uint64_t> rx_bytes_{0U};
    /** @brief Monotonic millisecond timestamp of the latest byte read on `Port` (`0` = never). */
    castle::atomic<int64_t> last_rx_ms_{0};
    /** @brief Cumulative count of successful UART or replay-file opens on `Port`. */
    castle::atomic<uint32_t> open_count_{0U};
    /** @brief Cumulative count of failed UART `open()` calls on `Port`. */
    castle::atomic<uint32_t> open_failures_{0U};
    /** @brief True while a `.rec` replay file is open and actively streaming on `Port`. */
    castle::atomic<bool> replay_open_{false};
    /** @brief True when a non-looping `.rec` replay session on `Port` reached EOF. */
    castle::atomic<bool> replay_done_{false};
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_PORT_RECEIVER_HPP
