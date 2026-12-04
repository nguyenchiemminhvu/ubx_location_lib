/**
 * @file recorder.hpp
 * @brief Record mode: writes the raw receiver buffers of every port to `<prefix>.port<N>.rec`.
 *
 * The receive threads only copy each buffer into a per-port castle::dsa::spsc_buffer_desc slot
 * (never blocking: a full ring drops the buffer and counts it). The recorder's own event_handler
 * thread drains the rings to the files, driven by the tick every `drain_period`, so slow storage
 * can never stall a 2 Mbaud receive loop. Recording starts at boot when
 * `transport_config::record_prefix` is set, and can be started/stopped at run time.
 */
#ifndef GNSS_HAL_RECORDER_HPP
#define GNSS_HAL_RECORDER_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/ubx_hal/record_format.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle/dsa/spsc_buffer_desc.hpp"
#include "castle/events/event_handler.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"
#include "castle_ext/io/file/file.hpp"

#include <stdint.h>

namespace gnss
{
namespace hal
{

/**
 * @brief Lock-free raw UART stream recorder writing per-port `.rec` captures on a background thread.
 *
 * Decouples 2 Mbaud UART reception from filesystem latency via one `spsc_buffer_desc` ring per port:
 * `port_receiver<Port>` produces 1 KiB chunks without blocking, while `gnss_rec` drains them every
 * `drain_period` (`50 ms`) and flushes/syncs files cleanly on `stop()`, `suspend()`, or `shutdown()`.
 */
class recorder final
    : public core::component<recorder>,
      private castle::events::sized_event_handler<8U, static_cast<castle::size_type>(GNSS_CFG_RECORDER_STACK_SIZE)>
{
    /** @brief Dedicated Castle event-handler worker thread (`gnss_rec`) performing file I/O. */
    using handler_type =
        castle::events::sized_event_handler<8U, static_cast<castle::size_type>(GNSS_CFG_RECORDER_STACK_SIZE)>;

public:
    /** @brief Byte capacity of each SPSC capture slot (`1024 B`). */
    static constexpr castle::size_type slot_size = record_format::max_chunk;
    /** @brief Number of SPSC slots per UART port (`GNSS_CFG_RECORDER_SLOTS`: `64` Linux, `4` Zephyr). */
    static constexpr castle::size_type slot_count = static_cast<castle::size_type>(GNSS_CFG_RECORDER_SLOTS);
    /** @brief Tick-driven interval between background SPSC ring drain passes (`50 ms`). */
    static constexpr gnss::milliseconds drain_period{50};

    /**
     * @brief Constructs the recorder bound to `config`.
     *
     * @param config Transport configuration providing port enables, `record_enabled`, and `record_prefix`.
     */
    explicit recorder(const config::transport_config& config) noexcept;

    /**
     * @brief Initializes the `gnss_rec` thread and starts boot recording if `record_on_boot` is set
     *        (or stops its worker thread when `record_enabled` is false).
     *
     * @return `castle::status::ok` on success, or thread/queue startup error.
     */
    castle::status init() noexcept;
    /**
     * @brief Periodic 10 ms tick hook (runs on `gnss_tick` thread); posts coalesced `drain()` every `drain_period`.
     *
     * @param delta Elapsed monotonic duration since the previous tick [ms].
     */
    void update(gnss::milliseconds delta) noexcept;
    /**
     * @brief Posts an immediate `drain()` flush when entering `suspended`; recording resumes seamlessly afterward.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Marks the recorder active again after `suspend()`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Flushes and closes any open `.rec` files synchronously (`stop_and_wait`) before joining `gnss_rec`.
     *
     * @return Result of joining the `gnss_rec` event-handler thread.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Starts recording all enabled hardware ports using `transport_config::record_prefix` (any thread).
     *
     * @return `ok` if the start request was queued, `unsupported` if recording is disabled, or `invalid_argument`.
     */
    castle::status start() noexcept;

    /**
     * @brief Starts recording all enabled hardware ports to `<prefix>.port<N>.rec` (any thread).
     *
     * Any previously active recording session is flushed and closed first on the `gnss_rec` thread.
     *
     * @param prefix Non-empty destination path prefix.
     * @return `ok` if queued, `unsupported` if disabled, `invalid_argument` if `prefix` is empty, or `full`.
     */
    castle::status start(const config::path_string& prefix) noexcept;

    /**
     * @brief Asynchronously stops recording, draining queued chunks and closing `.rec` files (any thread).
     *
     * @return `ok` if queued, `unsupported` if recording is disabled, or queue error status.
     */
    castle::status stop() noexcept;

    /**
     * @brief Stops recording and blocks up to `timeout` until all `.rec` files are synced and closed.
     *
     * Used before switching into replay mode or shutting down the `event_handler` thread.
     *
     * @param timeout Maximum monotonic wait duration (defaults to `2000 ms`).
     * @return `ok` when closed within `timeout`, `time_out`, `unsupported`, or queue error status.
     */
    castle::status stop_and_wait(gnss::milliseconds timeout = gnss::milliseconds(2000)) noexcept;

    /**
     * @brief Returns whether at least one `.rec` capture file is currently open and active (thread-safe).
     *
     * @return `true` while actively recording; `false` otherwise.
     */
    bool recording() const noexcept;

    /**
     * @brief Enqueues raw UART bytes read on `port` into its lock-free SPSC ring (`port_receiver<port>` thread only).
     *
     * Never blocks: splits `[data, data + size)` into `<= slot_size` chunks and increments
     * `channel::dropped` if the SPSC ring is momentarily full.
     *
     * @param port Source UART port index (`0` or `1`).
     * @param data Pointer to raw received bytes.
     * @param size Number of received bytes.
     */
    void capture(port_index port, const uint8_t* data, castle::size_type size) noexcept;

private:
    /** @brief Lock-free single-producer / single-consumer byte-slot ring descriptor type. */
    using ring_type = castle::dsa::spsc_buffer_desc<uint8_t, slot_size, slot_count>;

    /** @brief Per-UART-port SPSC capture buffer, output file handle, and telemetry counters. */
    struct channel
    {
        /** @brief Contiguous backing byte array for `ring` (`slot_size * slot_count` bytes). */
        castle::dsa::array<uint8_t, slot_size * slot_count> storage{};
        /** @brief Lock-free SPSC ring descriptor indexing `storage`. */
        ring_type ring{storage.data()};
        /** @brief Output `.rec` file handle owned exclusively by the `gnss_rec` thread. */
        castle::io::file::basic_file file{};
        /** @brief Atomic gate checked by `capture()` before acquiring write slots. */
        castle::atomic<bool> active{false};
        /** @brief Cumulative bytes enqueued into `ring` during the current session. */
        castle::atomic<uint64_t> bytes{0U};
        /** @brief Count of capture chunks dropped due to ring full or file write error. */
        castle::atomic<uint32_t> dropped{0U};
    };

    /** @brief Opens `<prefix>.port<N>.rec` files on the `gnss_rec` thread and activates capture channels. */
    void begin(const config::path_string& prefix) noexcept;
    /** @brief Deactivates channels, drains remaining SPSC slots, `fsync`s, and closes `.rec` files. */
    void finish() noexcept;
    /** @brief Drains all committed SPSC slots across ports to their open `.rec` files. */
    void drain() noexcept;
    /** @brief Releases any stale unread SPSC slots prior to starting a fresh recording session. */
    void discard_pending() noexcept;

    /** @brief Borrowed transport configuration node. */
    const config::transport_config& config_;
    /** @brief Per-port SPSC capture channels. */
    castle::dsa::array<channel, max_ports> channels_{};
    /** @brief Staging path prefix passed from `start(prefix)` to `gnss_rec` under `pending_lock_`. */
    config::path_string pending_prefix_{};   // handed to the recorder thread by start()
    /** @brief Yielding mutex protecting `pending_prefix_` handoff. */
    castle::sync::mutex pending_lock_{};
    /** @brief Atomic flag true while at least one port channel is actively recording. */
    castle::atomic<bool> recording_{false};
    /** @brief Coalescing flag ensuring at most one `drain()` event is pending from `update()`. */
    castle::atomic<bool> drain_posted_{false};
    /** @brief Monotonic ticket counter incremented by `stop_and_wait()` callers. */
    castle::atomic<uint32_t> stop_ticket_req_{0U};
    /** @brief Monotonic ticket counter updated by `gnss_rec` once `finish()` completes. */
    castle::atomic<uint32_t> stop_ticket_done_{0U};
    /** @brief Elapsed tick duration since the previous `drain()` post [ms]. */
    gnss::milliseconds since_drain_{0};      // tick thread
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_RECORDER_HPP
