/**
 * @file gnss_transport.hpp
 * @brief Owns the receiver UARTs (castle::io::uart) and provides per-port read/write.
 *
 * Threading contract:
 * - open()/close()/read() for a port are called by that port's receiver thread only (and by
 *   shutdown() after the receivers stopped), so the descriptor never changes under a reader.
 * - write() may be called from any thread; it is serialized with open()/close() by a per-port
 *   lock and bounded by `transport_config::write_timeout`.
 */
#ifndef GNSS_HAL_GNSS_TRANSPORT_HPP
#define GNSS_HAL_GNSS_TRANSPORT_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/ubx_hal/record_format.hpp"

#include "castle/core/config.hpp"
#include "castle/core/status.hpp"
#include "castle/core/traits.hpp"
#include "castle/dsa/array.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    #include "castle_ext/io/uart/uart.hpp"
#else
    #include "castle_ext/io/pty/pty.hpp"
    #include "castle_ext/io/uart/uart.hpp"
#endif

#include <stdint.h>

namespace gnss
{
namespace hal
{

/**
 * @brief Outcome of waiting for incoming UART data via `gnss_transport::wait_readable()`.
 */
enum class wait_result : uint8_t
{
    /** @brief At least one byte is ready to be read without blocking. */
    ready = 0U,
    /** @brief Timeout elapsed with no incoming bytes. */
    timeout = 1U,
    /** @brief Wait was interrupted (`EINTR` / wake signal) without hard descriptor failure. */
    interrupted = 2U,
    /** @brief Descriptor closed, hung up (`POLLHUP`), or reported an I/O error (`POLLERR`/`POLLNVAL`). */
    error = 3U
};

/**
 * @brief Runtime parameters governing `.rec` file stream replay across enabled ports.
 */
struct replay_params
{
    /** @brief Replay file path prefix (`<prefix>.port<N>.rec`) or direct file path on the first enabled port. */
    config::path_string prefix{};
    uint32_t bytes_per_second = 0U;   /**< 0 = max_bandwidth. */
    /** @brief True to seek back to byte 0 and continue replaying upon reaching end-of-file. */
    bool loop = false;
};

/**
 * @brief Hardware UART and replay-mode transport abstraction owning per-port `castle::io::uart` drivers.
 *
 * Enforces raw `8N1` non-blocking line discipline, verifies effective kernel `termios` speeds on
 * POSIX targets, serializes cross-thread `write()` calls against `open()`/`close()`/`change_baud()`,
 * and manages metadata transitions between live UART reception and `.rec` file replay.
 */
class gnss_transport final : public core::component<gnss_transport>
{
public:
    /** @brief Active compile-time transport strategy (`uart`, `pty_slave`, or `pty_master`). */
    static constexpr config::transport_mode mode = config::transport_config::mode;

    /**
     * @brief Constructs the transport component bound to `config`.
     *
     * @param config Borrowed transport configuration node from `service_graph`.
     */
    explicit gnss_transport(const config::transport_config& config) noexcept;

    /**
     * @brief Initializes port baud rates and validates configured hardware UARTs (or enters boot replay).
     *
     * @return `castle::status::ok` on valid configuration, or an error status aborting startup.
     */
    castle::status init() noexcept;
    /**
     * @brief Marks transport suspended (actual UART fds are closed by their owning `port_receiver` threads).
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Marks transport active again after `suspend()`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Closes all UART ports unconditionally after receiver threads have stopped.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status shutdown() noexcept;

    /** @brief A port is enabled when configured enabled and backed by a device (or replay file). */
    bool enabled(port_index port) const noexcept;
    /** @brief Replay mode: the receivers read recordings and nothing is ever written to a receiver. */
    bool replaying() const noexcept;
    /** @brief Resolves the replay file for `port` (allowing direct file fallback on the first enabled port). */
    castle::status resolve_replay_path(const config::path_string& prefix, port_index port,
                                       record_format::path_type& output) const noexcept;
    /** @brief True when at least one enabled port has a readable replay file for `prefix`. */
    bool has_replay_source(const config::path_string& prefix) const noexcept;
    /**
     * @brief Returns a thread-safe copy of the currently active `.rec` replay parameters.
     *
     * @return Snapshot of `replay_params_` taken under `replay_lock_`.
     */
    replay_params active_replay() const noexcept;
    /**
     * @brief Returns the static `port_config` for `port`.
     *
     * @param port Valid port index (`0 .. max_ports - 1`).
     * @return Const reference to `config_.ports[port]`.
     */
    const config::port_config& settings(port_index port) const noexcept;
    /**
     * @brief Returns the full `transport_config` node bound to this transport.
     *
     * @return Const reference to `config_`.
     */
    const config::transport_config& configuration() const noexcept;

    /** @brief Switches transport metadata into replay mode after ports are closed. */
    castle::status enter_replay(const config::path_string& prefix, uint32_t bytes_per_second, bool loop) noexcept;
    /** @brief Exits replay mode and validates configured hardware UART ports. */
    castle::status exit_replay() noexcept;

    /** @brief Opens the port at its active baud rate (the configured one until change_baud()). */
    castle::status open(port_index port, int* system_error = nullptr) noexcept;
    /** @brief Re-applies the line settings at another baud rate (baud-rate detection). */
    castle::status change_baud(port_index port, uint32_t baud_rate) noexcept;
    /**
     * @brief Queries the baud rate currently active (or scheduled for next `open()`) on `port` (thread-safe).
     *
     * @param port UART port index.
     * @return Active line speed in bps (`0U` if `port >= max_ports`).
     */
    uint32_t active_baud(port_index port) const noexcept;
    /**
     * @brief Closes `port`'s UART descriptor if open (serialized with `write()`).
     *
     * @param port UART port index.
     * @return `ok` on success, `invalid_argument` if `port >= max_ports`, or underlying close status.
     */
    castle::status close(port_index port) noexcept;
    /**
     * @brief Checks whether `port`'s hardware UART is currently open (thread-safe).
     *
     * @param port UART port index.
     * @return `true` if `port < max_ports` and currently open; `false` otherwise.
     */
    bool is_open(port_index port) const noexcept;
    /**
     * @brief Returns the underlying OS descriptor (POSIX fd or Zephyr port index, `-1` when closed).
     *
     * @param port UART port index.
     * @return Native handle or `-1`.
     */
    int native_handle(port_index port) const noexcept;
    /**
     * @brief Returns the allocated slave TTY path (`/dev/pts/<N>`) in `pty_master` mode, or
     *        `settings(port).device` in `uart` / `pty_slave` modes (thread-safe).
     *
     * @param port Logical port index.
     * @return Resolved peer endpoint path, or empty string when out-of-range / closed.
     */
    config::path_string peer_device(port_index port) const noexcept;
    /**
     * @brief Blocks up to `timeout` waiting for `port` to become readable (`poll` on POSIX, `rx_sem` on Zephyr).
     *
     * Must only be called by `port`'s dedicated `port_receiver` thread.
     *
     * @param port UART port index.
     * @param timeout Maximum wait duration [ms].
     * @return `wait_result` classification (`ready`, `timeout`, `interrupted`, or `error`).
     */
    wait_result wait_readable(port_index port, milliseconds timeout) noexcept;
    /**
     * @brief Interrupts an in-progress `wait_readable(port, ...)` on RTOS targets (`wake_reader()`; POSIX no-op).
     *
     * @param port UART port index to wake.
     */
    void wake(port_index port) noexcept;
    /**
     * @brief Non-blocking read of up to `capacity` bytes from `port` (`port_receiver` thread only).
     *
     * @param port UART port index.
     * @param[out] buffer Destination byte buffer.
     * @param capacity Maximum number of bytes to read.
     * @param[out] received Number of bytes actually read (`0` when `empty`).
     * @param[out] system_error Optional pointer receiving `errno` on `system_call_error`.
     * @return `ok` when bytes were read, `empty` on `EAGAIN`, `invalid_argument`, or `system_call_error`.
     */
    castle::status read(port_index port, uint8_t* buffer, castle::size_type capacity,
                        castle::size_type& received, int* system_error = nullptr) noexcept;
    /**
     * @brief Writes all `size` bytes of `data` to `port` within `transport_config::write_timeout` (any thread).
     *
     * Serialized per port via `port_slot::lock`. Rejected with `unsupported` when chip control is
     * disabled, `port` is disabled, or replay mode is active.
     *
     * @param port Target UART port index (normally `control_port`).
     * @param data Pointer to outbound frame bytes.
     * @param size Number of bytes to transmit.
     * @return `ok` when all bytes were written, `time_out`, `unsupported`, `not_configured`, or I/O error.
     */
    castle::status write(port_index port, const uint8_t* data, castle::size_type size) noexcept;

private:
    /** @brief True when compiled against Zephyr's devicetree DMA/IRQ UART driver. */
    static constexpr bool uses_zephyr_uart =
        (CASTLE_USING_ZEPHYR != 0) && (mode == config::transport_mode::uart);
    /** @brief True when `gnss_transport` allocates a POSIX PTY master (`castle::io::pty::pty`). */
    static constexpr bool uses_pty_master = (mode == config::transport_mode::pty_master);

#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    /** @brief Zephyr RTOS DMA/IRQ + `ring_buf` UART driver. */
    using uart_driver = castle::io::uart::zephyr_uart<static_cast<castle::size_type>(GNSS_CFG_UART_RING_SIZE),
                                                      static_cast<castle::size_type>(GNSS_CFG_UART_DMA_BUF_SIZE)>;
#else
    /** @brief Compile-time selected POSIX stream driver (`castle::io::pty::pty` or `castle::io::uart::linux_uart`). */
    using uart_driver = castle::meta::conditional_t<uses_pty_master,
                                                    castle::io::pty::pty,
                                                    castle::io::uart::linux_uart>;
#endif

    /** @brief Per-port driver instance, TX/config lock, and atomic link metadata. */
    struct port_slot
    {
        /** @brief Underlying platform UART or PTY master driver handle. */
        uart_driver uart{};
        /** @brief Yielding mutex serializing `open()`, `close()`, `change_baud()`, and `write()`. */
        mutable castle::sync::mutex lock{};
        /** @brief Atomic mirror of whether `uart` is currently open and verified. */
        castle::atomic<bool> open{false};
        /** @brief Active (or pending) baud rate in bps. */
        castle::atomic<uint32_t> baud{0U};
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_UART)
        /** @brief Cooperative poll wake flag for Zephyr `native_sim` POSIX descriptor waits. */
        castle::atomic<bool> wake_requested{false};
#endif
    };

    /** @brief Builds raw `8N1` non-blocking `uart_config` settings for `port` at `baud_rate`. */
    castle::io::uart::uart_config line_settings(port_index port, uint32_t baud_rate) const noexcept;
    /** @brief Validates enabled UART endpoints and baud rates during `init()` and `exit_replay()`. */
    castle::status validate_uart_ports() noexcept;

    /** @brief Borrowed transport configuration node. */
    const config::transport_config& config_;
    /** @brief Per-port UART driver slots. */
    castle::dsa::array<port_slot, max_ports> ports_{};
    /** @brief Mutex protecting `replay_params_` reads and updates. */
    mutable castle::sync::mutex replay_lock_{};
    /** @brief Active `.rec` replay parameters when `replaying_` is true. */
    replay_params replay_params_{};
    /** @brief Per-port flag indicating whether a readable `.rec` file was resolved for replay. */
    castle::dsa::array<castle::atomic<bool>, max_ports> replay_available_{};
    /** @brief Atomic flag true while transport is in `.rec` stream replay mode. */
    castle::atomic<bool> replaying_{false};
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_GNSS_TRANSPORT_HPP
