/**
 * @file gnss_transport.cpp
 * @brief POSIX `termios` and Zephyr UART/replay implementation of `hal::gnss_transport`.
 */
#include "gnss/ubx_hal/gnss_transport.hpp"

#include "gnss/common/log.hpp"
#include "gnss/ubx_hal/record_format.hpp"

#include "castle/dsa/string_view.hpp"

#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    #include <zephyr/device.h>
    #include <zephyr/devicetree.h>
#else
    #include "castle_ext/io/fd/poll.hpp"

    #include <errno.h>
    #include <termios.h>
    #include <unistd.h>
#endif

namespace gnss
{
namespace hal
{

namespace
{

/** @brief Log subsystem tag for UART transport and replay transitions. */
constexpr const char* tag = "transport";

#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
/**
 * @brief Resolves a Zephyr UART `struct device*` from devicetree `chosen` aliases or `device_get_binding()`.
 *
 * @param port Logical host port index (`0` -> `zephyr,gnss-uart`, `1` -> `zephyr,gnss-uart-aux`).
 * @param spec Configured device name or `"default"` alias.
 * @return Pointer to the resolved Zephyr kernel device, or `nullptr` if not found/empty.
 */
const struct device* resolve_zephyr_uart(port_index port, const config::path_string& spec) noexcept
{
    if (spec.empty())
    {
        return nullptr;
    }
    const castle::dsa::string_view name = spec.view();
    #if DT_HAS_CHOSEN(zephyr_gnss_uart)
    if ((name == castle::dsa::string_view("zephyr,gnss-uart"))
        || ((port == 0U) && (name == castle::dsa::string_view("default"))))
    {
        return DEVICE_DT_GET(DT_CHOSEN(zephyr_gnss_uart));
    }
    #endif
    #if DT_HAS_CHOSEN(zephyr_gnss_uart_aux)
    if ((name == castle::dsa::string_view("zephyr,gnss-uart-aux"))
        || ((port == 1U) && (name == castle::dsa::string_view("default"))))
    {
        return DEVICE_DT_GET(DT_CHOSEN(zephyr_gnss_uart_aux));
    }
    #endif
    return device_get_binding(spec.c_str());
}
#else
/**
 * @brief Returns `true` when `spec` requests an anonymous PTY master without a filesystem symlink.
 */
bool is_anonymous_pty_spec(castle::dsa::string_view spec) noexcept
{
    return (spec == castle::dsa::string_view("auto")) || (spec == castle::dsa::string_view("ptmx"));
}

/**
 * @brief Reads back kernel `termios` via `tcgetattr()` and confirms input/output `speed_t` match `baud_rate`.
 */
castle::status verify_effective_speed_fd(int descriptor, port_index port, uint32_t baud_rate,
                                         int* system_error) noexcept
{
    // tcsetattr() reports success when any requested change took effect, and the serial core
    // silently replaces a rate it cannot produce: read back what the driver kept.
    if (system_error != nullptr)
    {
        *system_error = 0;
    }
    struct termios applied{};
    if (::tcgetattr(descriptor, &applied) != 0)
    {
        const int error = errno;
        if (system_error != nullptr)
        {
            *system_error = error;
        }
        log::warning(tag, "port ", port, ": cannot read back termios (errno ", error, ")");
        return castle::status::system_call_error;
    }
    speed_t expected = 0;
    if (!castle::io::uart::detail::baud_to_native(baud_rate, expected))
    {
        return castle::status::unsupported;
    }
    // Compare with `stty -F <tty> -a` under another program (gnss-manager: cflag 0x18bb, iflag 0x4).
    log::info(tag, "port ", port, ": termios cflag ", log::hex(static_cast<uint32_t>(applied.c_cflag), 4U), " iflag ",
              log::hex(static_cast<uint32_t>(applied.c_iflag), 4U), " oflag ",
              log::hex(static_cast<uint32_t>(applied.c_oflag), 4U), " lflag ",
              log::hex(static_cast<uint32_t>(applied.c_lflag), 4U), " VMIN ",
              static_cast<uint32_t>(applied.c_cc[VMIN]), " VTIME ", static_cast<uint32_t>(applied.c_cc[VTIME]));
    if ((::cfgetospeed(&applied) != expected) || (::cfgetispeed(&applied) != expected))
    {
        log::warning(tag, "port ", port, ": driver did not keep ", baud_rate, " baud (ospeed code ",
                     static_cast<uint32_t>(::cfgetospeed(&applied)), ", expected ", static_cast<uint32_t>(expected),
                     ")");
        return castle::status::unsupported;
    }
    return castle::status::ok;
}

/** @brief Validates a compile-time selected POSIX port driver (`linux_uart` or `pty`). */
template <typename Driver>
castle::status validate_posix_port(port_index port, const config::port_config& cfg,
                                   config::transport_mode active_mode) noexcept
{
    CASTLE_IF_CONSTEXPR (castle::meta::is_same<Driver, castle::io::pty::pty>::value)
    {
        static_cast<void>(active_mode);
        if (cfg.baud_rate == 0U)
        {
            log::error(tag, "port ", port, " ", cfg.device, " invalid baud rate 0");
            return castle::status::invalid_config;
        }
        const char* link = is_anonymous_pty_spec(cfg.device.view()) ? nullptr : cfg.device.c_str();
        const castle::io::pty::pty_config probe(link, true, true, true);
        const castle::status valid = castle::io::pty::validate_config(probe);
        if (valid != castle::status::ok)
        {
            log::error(tag, "port ", port, " PTY master ", cfg.device, " invalid settings: ", log::to_string(valid));
            return valid;
        }
        log::info(tag, "port ", port, (port == control_port) ? " (control) " : " (data) ",
                  "PTY master (", cfg.device, ")");
        return castle::status::ok;
    }
    else
    {
        static_cast<void>(&is_anonymous_pty_spec);
        const castle::io::uart::uart_config probe(cfg.device.c_str(), cfg.baud_rate);
        const castle::status valid = castle::io::uart::validate_config(probe);
        if (valid != castle::status::ok)
        {
            log::error(tag, "port ", port, " ", cfg.device, " invalid settings (baud ",
                       cfg.baud_rate, "): ", log::to_string(valid));
            return valid;
        }
        log::info(tag, "port ", port, (port == control_port) ? " (control) " : " (data) ",
                  (active_mode == config::transport_mode::pty_slave) ? "PTY slave " : "",
                  cfg.device, " @ ", cfg.baud_rate, " baud");
        return castle::status::ok;
    }
}

/** @brief Opens a compile-time selected POSIX port driver (`linux_uart` or `pty`). */
template <typename Driver>
castle::status open_posix_port(Driver& driver, port_index port, const config::port_config& cfg,
                               const castle::io::uart::uart_config& uart_settings, int* system_error) noexcept
{
    CASTLE_IF_CONSTEXPR (castle::meta::is_same<Driver, castle::io::pty::pty>::value)
    {
        static_cast<void>(uart_settings);
        static_cast<void>(&verify_effective_speed_fd);
        const char* link = is_anonymous_pty_spec(cfg.device.view()) ? nullptr : cfg.device.c_str();
        const castle::io::pty::pty_config pty_cfg(link, true, true, true);
        const castle::status result = driver.open(pty_cfg, system_error);
        if (result != castle::status::ok)
        {
            return result;
        }
        static_cast<void>(driver.flush_input());
        if (link != nullptr)
        {
            log::info(tag, "port ", port, ": PTY master allocated ", driver.slave_path(), " -> ", link);
        }
        else
        {
            log::info(tag, "port ", port, ": PTY master allocated ", driver.slave_path());
        }
        return castle::status::ok;
    }
    else
    {
        static_cast<void>(cfg);
        const castle::status result = driver.open(uart_settings, system_error);
        if (result != castle::status::ok)
        {
            return result;
        }
        // Drop bytes buffered by the driver before we were listening (possibly at another baud).
        static_cast<void>(driver.flush_input());
        const castle::status verified =
            verify_effective_speed_fd(driver.native_handle(), port, uart_settings.baud_rate, system_error);
        if (verified != castle::status::ok)
        {
            // A port silently running at the driver's fallback rate would only deliver noise.
            static_cast<void>(driver.close());
            return verified;
        }
        return castle::status::ok;
    }
}

/** @brief Reconfigures baud rate on a compile-time selected POSIX port driver (`linux_uart` or `pty`). */
template <typename Driver>
castle::status change_posix_baud(Driver& driver, castle::sync::mutex& lock, castle::atomic<uint32_t>& active_baud,
                                 port_index port, const castle::io::uart::uart_config& settings,
                                 const castle::io::uart::uart_config& previous_settings) noexcept
{
    CASTLE_IF_CONSTEXPR (castle::meta::is_same<Driver, castle::io::pty::pty>::value)
    {
        static_cast<void>(port);
        static_cast<void>(previous_settings);
        if (settings.baud_rate == 0U)
        {
            return castle::status::invalid_config;
        }
        castle::sync::scoped_lock guard(lock);
        active_baud.store(settings.baud_rate, castle::memory_order_release);
        if (driver.is_open())
        {
            static_cast<void>(driver.flush_input());
        }
        return castle::status::ok;
    }
    else
    {
        const castle::status valid = castle::io::uart::validate_config(settings);
        if (valid != castle::status::ok)
        {
            return valid;
        }
        castle::sync::scoped_lock guard(lock);
        const uint32_t previous = active_baud.load(castle::memory_order_acquire);
        active_baud.store(settings.baud_rate, castle::memory_order_release);
        if (!driver.is_open())
        {
            return castle::status::ok;   // applied by the next open()
        }
        castle::status result = driver.configure(settings);
        if (result == castle::status::ok)
        {
            result = verify_effective_speed_fd(driver.native_handle(), port, settings.baud_rate, nullptr);
        }
        if (result != castle::status::ok)
        {
            // Back to the last rate the driver accepted, so the port stays usable.
            active_baud.store(previous, castle::memory_order_release);
            static_cast<void>(driver.configure(previous_settings));
            return result;
        }
        static_cast<void>(driver.flush_input());
        return castle::status::ok;
    }
}

/** @brief Queries the peer device path for a compile-time selected POSIX port driver. */
template <typename Driver>
void query_posix_peer_device(const Driver& driver, castle::sync::mutex& lock,
                             const config::path_string& configured, config::path_string& output) noexcept
{
    CASTLE_IF_CONSTEXPR (castle::meta::is_same<Driver, castle::io::pty::pty>::value)
    {
        static_cast<void>(configured);
        castle::sync::scoped_lock guard(lock);
        if (driver.is_open())
        {
            static_cast<void>(output.assign(driver.slave_path()));
        }
    }
    else
    {
        static_cast<void>(driver);
        static_cast<void>(lock);
        output = configured;
    }
}
#endif

} // namespace

/**
 * @details Binds `config_` and initializes per-port `replay_available_` flags to `false`.
 */
gnss_transport::gnss_transport(const config::transport_config& config) noexcept
    : config_(config)
{
    for (castle::atomic<bool>& flag : replay_available_)
    {
        flag.store(false, castle::memory_order_relaxed);
    }
}

/**
 * @brief Seeds per-port baud rates and enters boot replay (if configured) or validates hardware UARTs.
 *
 * @return `ok` on success, or validation/replay error status.
 */
castle::status gnss_transport::init() noexcept
{
    for (port_index port = 0U; port < max_ports; ++port)
    {
        ports_[port].baud.store(config_.ports[port].baud_rate, castle::memory_order_release);
    }
    if (config_.replay_enabled && config_.replay_on_boot && !config_.replay_prefix.empty())
    {
        const castle::status entered =
            enter_replay(config_.replay_prefix, config_.replay_bytes_per_second, config_.replay_loop);
        if (entered != castle::status::ok)
        {
            return entered;
        }
        static_cast<void>(lifecycle_.activate());
        return castle::status::ok;
    }
    const castle::status valid = validate_uart_ports();
    if (valid != castle::status::ok)
    {
        return valid;
    }
    static_cast<void>(lifecycle_.activate());
    return castle::status::ok;
}

/**
 * @brief Verifies enabled UART ports have non-empty device paths and driver-supported initial baud rates.
 *
 * @return `ok` when all enabled ports validate cleanly, `invalid_config`, or `not_configured`.
 */
castle::status gnss_transport::validate_uart_ports() noexcept
{
    if (config_.ports[control_port].enabled && config_.ports[control_port].device.empty())
    {
        log::error(tag, "control port 0 has no device path");
        return castle::status::invalid_config;
    }
    for (port_index port = 0U; port < max_ports; ++port)
    {
        if (!config_.ports[port].enabled || config_.ports[port].device.empty())
        {
            log::info(tag, "port ", port, " disabled");
            continue;
        }
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
        if (config_.ports[port].baud_rate == 0U)
        {
            log::error(tag, "port ", port, " ", config_.ports[port].device, " invalid baud rate 0");
            return castle::status::invalid_config;
        }
        if (resolve_zephyr_uart(port, config_.ports[port].device) == nullptr)
        {
            log::error(tag, "port ", port, " Zephyr UART device '", config_.ports[port].device, "' not found");
            return castle::status::not_configured;
        }
        log::info(tag, "port ", port, (port == control_port) ? " (control) " : " (data) ",
                  config_.ports[port].device, " @ ", config_.ports[port].baud_rate, " baud");
#else
        const castle::status valid = validate_posix_port<uart_driver>(port, config_.ports[port], mode);
        if (valid != castle::status::ok)
        {
            return valid;
        }
#endif
        ports_[port].baud.store(config_.ports[port].baud_rate, castle::memory_order_release);
    }
    return castle::status::ok;
}

/** @brief Transitions transport lifecycle to `suspended` (receiver threads close descriptors). */
castle::status gnss_transport::suspend() noexcept
{
    // Ports are closed by their receiver threads; nothing else holds the hardware.
    static_cast<void>(lifecycle_.suspend());
    return castle::status::ok;
}

/** @brief Transitions transport lifecycle from `suspended` back to `active`. */
castle::status gnss_transport::resume() noexcept
{
    static_cast<void>(lifecycle_.resume());
    return castle::status::ok;
}

/** @brief Transitions transport lifecycle to `stopped` and closes any open UART descriptors. */
castle::status gnss_transport::shutdown() noexcept
{
    if (!lifecycle_.stop())
    {
        return castle::status::ok;
    }
    for (port_index port = 0U; port < max_ports; ++port)
    {
        static_cast<void>(close(port));
    }
    return castle::status::ok;
}

/**
 * @brief Checks whether `port` is enabled and backed by either a live UART device or an available replay file.
 *
 * @param port Logical UART port index.
 * @return `true` if `port` should run an active receive/replay session; `false` otherwise.
 */
bool gnss_transport::enabled(port_index port) const noexcept
{
    if ((port >= max_ports) || !config_.ports[port].enabled)
    {
        return false;
    }
    if (replaying())
    {
        return replay_available_[port].load(castle::memory_order_acquire);
    }
    return !config_.ports[port].device.empty();
}

/** @brief Returns `true` while transport is operating in `.rec` stream replay mode. */
bool gnss_transport::replaying() const noexcept
{
    return replaying_.load(castle::memory_order_acquire);
}

/**
 * @brief Resolves `<prefix>.port<port>.rec` (allowing direct-file fallback on the first enabled port).
 *
 * @param prefix Replay file prefix or direct `.rec` path.
 * @param port Logical UART port index.
 * @param[out] output Resolved readable file path.
 * @return `ok` if readable, `not_configured` if `port` is disabled, `not_found`, or `out_of_range`.
 */
castle::status gnss_transport::resolve_replay_path(const config::path_string& prefix, port_index port,
                                                   record_format::path_type& output) const noexcept
{
    if ((port >= max_ports) || !config_.ports[port].enabled)
    {
        return castle::status::not_configured;
    }
    port_index first_enabled = max_ports;
    for (port_index idx = 0U; idx < max_ports; ++idx)
    {
        if (config_.ports[idx].enabled)
        {
            first_enabled = idx;
            break;
        }
    }
    return record_format::resolve_replay_path(prefix, port, output, port == first_enabled);
}

/**
 * @brief Tests whether `prefix` resolves to at least one readable `.rec` file on an enabled port.
 *
 * @param prefix Candidate replay prefix or file path.
 * @return `true` when replay is enabled and at least one port source exists; `false` otherwise.
 */
bool gnss_transport::has_replay_source(const config::path_string& prefix) const noexcept
{
    if (!config_.replay_enabled || prefix.empty())
    {
        return false;
    }
    for (port_index port = 0U; port < max_ports; ++port)
    {
        record_format::path_type path{};
        if (resolve_replay_path(prefix, port, path) == castle::status::ok)
        {
            return true;
        }
    }
    return false;
}

/** @brief Returns a copy of `replay_params_` protected by `replay_lock_`. */
replay_params gnss_transport::active_replay() const noexcept
{
    castle::sync::scoped_lock guard(replay_lock_);
    return replay_params_;
}

/**
 * @brief Validates replay files for `prefix`, closes hardware UARTs, and switches transport into replay mode.
 *
 * @param prefix Replay file prefix or direct path.
 * @param bytes_per_second Throughput cap in B/s (`0U` = unthrottled).
 * @param loop `true` to loop continuously at EOF.
 * @return `ok` on success, `unsupported`, `invalid_argument`, or `not_found`.
 */
castle::status gnss_transport::enter_replay(const config::path_string& prefix, uint32_t bytes_per_second,
                                            bool loop) noexcept
{
    if (!config_.replay_enabled)
    {
        return castle::status::unsupported;
    }
    if (prefix.empty())
    {
        return castle::status::invalid_argument;
    }
    castle::dsa::array<bool, max_ports> available{};
    bool any_available = false;
    for (port_index port = 0U; port < max_ports; ++port)
    {
        record_format::path_type path{};
        available[port] = (resolve_replay_path(prefix, port, path) == castle::status::ok);
        any_available = any_available || available[port];
    }
    if (!any_available)
    {
        log::error(tag, "no readable replay file for enabled ports (", prefix, ")");
        return castle::status::not_found;
    }
    for (port_index port = 0U; port < max_ports; ++port)
    {
        static_cast<void>(close(port));
    }
    {
        castle::sync::scoped_lock guard(replay_lock_);
        replay_params_.prefix = prefix;
        replay_params_.bytes_per_second = bytes_per_second;
        replay_params_.loop = loop;
    }
    for (port_index port = 0U; port < max_ports; ++port)
    {
        replay_available_[port].store(available[port], castle::memory_order_release);
        if (available[port])
        {
            record_format::path_type path{};
            static_cast<void>(resolve_replay_path(prefix, port, path));
            if (bytes_per_second == 0U)
            {
                log::info(tag, "port ", port, " replays ", path, " at max_bandwidth", loop ? ", looping" : "");
            }
            else
            {
                log::info(tag, "port ", port, " replays ", path, " at ", bytes_per_second, " B/s",
                          loop ? ", looping" : "");
            }
        }
    }
    replaying_.store(true, castle::memory_order_release);
    return castle::status::ok;
}

/**
 * @brief Clears replay mode flags and re-validates configured hardware UART endpoints.
 *
 * @return Result of `validate_uart_ports()`.
 */
castle::status gnss_transport::exit_replay() noexcept
{
    replaying_.store(false, castle::memory_order_release);
    for (port_index port = 0U; port < max_ports; ++port)
    {
        replay_available_[port].store(false, castle::memory_order_release);
    }
    return validate_uart_ports();
}

/** @brief Returns static `port_config` settings for `port`. */
const config::port_config& gnss_transport::settings(port_index port) const noexcept
{
    return config_.ports[port];
}

/** @brief Returns the full `transport_config` struct bound to this instance. */
const config::transport_config& gnss_transport::configuration() const noexcept
{
    return config_;
}

/**
 * @brief Opens hardware UART `port` at its active baud rate, flushes stale RX bytes, and verifies kernel speed.
 *
 * @param port Logical UART port index.
 * @param[out] system_error Optional pointer receiving `errno` on failure.
 * @return `ok` on verified open, `not_configured`, `unsupported` on baud substitution, or `system_call_error`.
 */
castle::status gnss_transport::open(port_index port, int* system_error) noexcept
{
    if (!enabled(port) || replaying())
    {
        return castle::status::not_configured;
    }
    port_slot& slot = ports_[port];
    castle::sync::scoped_lock guard(slot.lock);
    if (slot.uart.is_open())
    {
        return castle::status::ok;
    }
    const uint32_t baud_rate = slot.baud.load(castle::memory_order_acquire);
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    const struct device* dev = resolve_zephyr_uart(port, config_.ports[port].device);
    if (dev == nullptr)
    {
        return castle::status::not_configured;
    }
    log::info(tag, "port ", port, ": opening ", config_.ports[port].device, " @ ", baud_rate, " baud");
    const castle::status result = slot.uart.open(dev, line_settings(port, baud_rate), system_error);
    if (result != castle::status::ok)
    {
        return result;
    }
#else
    const castle::status opened = open_posix_port(slot.uart, port, config_.ports[port],
                                                  line_settings(port, baud_rate), system_error);
    if (opened != castle::status::ok)
    {
        return opened;
    }
#endif
    slot.open.store(true, castle::memory_order_release);
    return castle::status::ok;
}

/**
 * @brief Updates `port`'s baud rate (reconfiguring live `termios`/UART and rolling back if rejected by driver).
 *
 * @param port Logical UART port index.
 * @param baud_rate New candidate line speed in bps.
 * @return `ok` on verified speed change, `not_configured`, `invalid_config`, or `unsupported`.
 */
castle::status gnss_transport::change_baud(port_index port, uint32_t baud_rate) noexcept
{
    if (!enabled(port) || replaying())
    {
        return castle::status::not_configured;
    }
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    if (baud_rate == 0U)
    {
        return castle::status::invalid_config;
    }
    const castle::io::uart::uart_config settings = line_settings(port, baud_rate);
    port_slot& slot = ports_[port];
    castle::sync::scoped_lock guard(slot.lock);
    const uint32_t previous = slot.baud.load(castle::memory_order_acquire);
    slot.baud.store(baud_rate, castle::memory_order_release);
    if (!slot.uart.is_open())
    {
        return castle::status::ok;
    }
    const castle::status result = slot.uart.configure(settings);
    if (result != castle::status::ok)
    {
        slot.baud.store(previous, castle::memory_order_release);
        static_cast<void>(slot.uart.configure(line_settings(port, previous)));
        return result;
    }
    static_cast<void>(slot.uart.flush_input());
    return castle::status::ok;
#else
    port_slot& slot = ports_[port];
    const uint32_t previous = slot.baud.load(castle::memory_order_acquire);
    return change_posix_baud(slot.uart, slot.lock, slot.baud, port,
                             line_settings(port, baud_rate), line_settings(port, previous));
#endif
}

/** @brief Returns the active (or pending) baud rate in bps for `port`. */
uint32_t gnss_transport::active_baud(port_index port) const noexcept
{
    return (port < max_ports) ? ports_[port].baud.load(castle::memory_order_acquire) : 0U;
}

/**
 * @brief Constructs raw `8N1`, non-blocking, flow-control-free `uart_config` settings with 1 ms pre-flush settle.
 *
 * @param port Logical UART port index.
 * @param baud_rate Desired baud rate in bps.
 * @return Configured `castle::io::uart::uart_config`.
 */
castle::io::uart::uart_config gnss_transport::line_settings(port_index port, uint32_t baud_rate) const noexcept
{
    // Raw 8N1, no flow control, non-blocking (the receiver thread waits in poll() / rx_sem).
    return castle::io::uart::uart_config(config_.ports[port].device.c_str(),
                                         baud_rate,
                                         castle::io::uart::data_bits::eight,
                                         castle::io::uart::parity::none,
                                         castle::io::uart::stop_bits::one,
                                         castle::io::uart::flow_control::none,
                                         0U,
                                         0U,
                                         true,
                                         true,
                                         1000U);
}


/** @brief Closes hardware UART `port` under `slot.lock` and clears `slot.open`. */
castle::status gnss_transport::close(port_index port) noexcept
{
    if (port >= max_ports)
    {
        return castle::status::invalid_argument;
    }
    port_slot& slot = ports_[port];
    castle::sync::scoped_lock guard(slot.lock);
    slot.open.store(false, castle::memory_order_release);
    if (!slot.uart.is_open())
    {
        return castle::status::ok;
    }
    return slot.uart.close();
}

/** @brief Returns whether hardware UART `port` is currently marked open. */
bool gnss_transport::is_open(port_index port) const noexcept
{
    return (port < max_ports) && ports_[port].open.load(castle::memory_order_acquire);
}

/** @brief Returns the native POSIX fd or Zephyr port index (`-1` when closed/out of range). */
int gnss_transport::native_handle(port_index port) const noexcept
{
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    return is_open(port) ? static_cast<int>(port) : -1;
#else
    return (port < max_ports) ? ports_[port].uart.native_handle() : -1;
#endif
}

/** @brief Returns the allocated PTY slave path in `pty_master` mode or `settings(port).device` otherwise. */
config::path_string gnss_transport::peer_device(port_index port) const noexcept
{
    config::path_string result{};
    if (port >= max_ports)
    {
        return result;
    }
#if !CASTLE_USING_ZEPHYR || (GNSS_CFG_TRANSPORT_MODE != GNSS_TRANSPORT_MODE_UART)
    const port_slot& slot = ports_[port];
    query_posix_peer_device(slot.uart, slot.lock, config_.ports[port].device, result);
    return result;
#else
    return config_.ports[port].device;
#endif
}

/**
 * @details Delegates to `zephyr_uart::wait_readable()` on Zephyr hardware UART, cooperative
 *          non-blocking `poll` + `sleep_for` slices on Zephyr `native_sim`, or blocking
 *          `castle::io::fd::wait_fd(poll_read)` on POSIX.
 */
wait_result gnss_transport::wait_readable(port_index port, milliseconds timeout) noexcept
{
    if ((port >= max_ports) || !is_open(port))
    {
        return wait_result::error;
    }
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    const castle::status waited = ports_[port].uart.wait_readable(static_cast<int32_t>(timeout.count()));
    if (waited == castle::status::ok)
    {
        return wait_result::ready;
    }
    if (waited == castle::status::time_out)
    {
        return wait_result::timeout;
    }
    return wait_result::error;
#elif CASTLE_USING_ZEPHYR
    port_slot& slot = ports_[port];
    slot.wake_requested.store(false, castle::memory_order_release);
    const milliseconds deadline = monotonic_now() + timeout;
    for (;;)
    {
        if (!is_open(port))
        {
            return wait_result::error;
        }
        short revents = 0;
        const castle::status waited =
            castle::io::fd::wait_fd(slot.uart.native_handle(), castle::io::fd::poll_read, 0, revents);
        if (waited == castle::status::ok)
        {
            if ((revents & (castle::io::fd::poll_error | castle::io::fd::poll_hangup | castle::io::fd::poll_invalid))
                != 0)
            {
                return wait_result::error;
            }
            if ((revents & castle::io::fd::poll_read) != 0)
            {
                return wait_result::ready;
            }
        }
        else if (waited != castle::status::time_out)
        {
            return wait_result::interrupted;
        }
        if (slot.wake_requested.exchange(false, castle::memory_order_acq_rel))
        {
            return wait_result::interrupted;
        }
        const milliseconds remaining = deadline - monotonic_now();
        if (remaining.count() <= 0)
        {
            return wait_result::timeout;
        }
        const milliseconds slice = (remaining < milliseconds(5)) ? remaining : milliseconds(5);
        castle::sync::sleep_for(slice);
    }
#else
    short revents = 0;
    const castle::status waited = castle::io::fd::wait_fd(ports_[port].uart.native_handle(), castle::io::fd::poll_read,
                                                          static_cast<int>(timeout.count()), revents);
    if (waited == castle::status::time_out)
    {
        return wait_result::timeout;
    }
    if (waited != castle::status::ok)
    {
        return wait_result::interrupted;
    }
    if ((revents & (castle::io::fd::poll_error | castle::io::fd::poll_hangup | castle::io::fd::poll_invalid)) != 0)
    {
        return wait_result::error;
    }
    return ((revents & castle::io::fd::poll_read) != 0) ? wait_result::ready : wait_result::timeout;
#endif
}

/** @brief Wakes a blocked Zephyr `wait_readable()` call on `port` (no-op on POSIX where `poll_timeout` bounds waits). */
void gnss_transport::wake(port_index port) noexcept
{
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    if (port < max_ports)
    {
        ports_[port].uart.wake_reader();
    }
#elif CASTLE_USING_ZEPHYR
    if (port < max_ports)
    {
        ports_[port].wake_requested.store(true, castle::memory_order_release);
    }
#else
    static_cast<void>(port);
#endif
}

/**
 * @details Forwards directly to `ports_[port].uart.read_some()` without locking (single-reader contract).
 */
castle::status gnss_transport::read(port_index port, uint8_t* buffer, castle::size_type capacity,
                                    castle::size_type& received, int* system_error) noexcept
{
    received = 0U;
    if (port >= max_ports)
    {
        return castle::status::invalid_argument;
    }
    return ports_[port].uart.read_some(buffer, capacity, received, system_error);
}

/**
 * @details Serializes under `slot.lock` and loops on `write_some()` + `poll_write` up to `config_.write_timeout`.
 */
castle::status gnss_transport::write(port_index port, const uint8_t* data, castle::size_type size) noexcept
{
    if (port >= max_ports)
    {
        return castle::status::invalid_argument;
    }
    if (!config_.chip_control_enabled || !config_.ports[port].enabled)
    {
        return castle::status::unsupported;
    }
    if (replaying())
    {
        return castle::status::unsupported;   // a recording cannot be commanded
    }
    port_slot& slot = ports_[port];
    castle::sync::scoped_lock guard(slot.lock);
    if (!slot.uart.is_open())
    {
        return castle::status::not_configured;
    }
#if CASTLE_USING_ZEPHYR && (GNSS_CFG_TRANSPORT_MODE == GNSS_TRANSPORT_MODE_UART)
    castle::size_type sent = 0U;
    return slot.uart.write_all(data, size, static_cast<int32_t>(config_.write_timeout.count()), sent);
#else
    const milliseconds deadline = monotonic_now() + config_.write_timeout;
    castle::size_type sent = 0U;
    while (sent < size)
    {
        castle::size_type count = 0U;
        const castle::status result = slot.uart.write_some(data + sent, size - sent, count);
        sent += count;
        if (result == castle::status::ok)
        {
            continue;
        }
        if (result != castle::status::full)
        {
            return result;
        }
        // Transmit queue full on the non-blocking descriptor: wait for room, bounded.
        const milliseconds remaining = deadline - monotonic_now();
        if (remaining.count() <= 0)
        {
            return castle::status::time_out;
        }
    #if CASTLE_USING_ZEPHYR
        short revents = 0;
        const castle::status waited =
            castle::io::fd::wait_fd(slot.uart.native_handle(), castle::io::fd::poll_write, 0, revents);
        if ((waited != castle::status::ok) && (waited != castle::status::time_out)
            && (waited != castle::status::system_call_error))
        {
            return waited;
        }
        if (waited == castle::status::time_out)
        {
            castle::sync::sleep_for(milliseconds(1));
        }
    #else
        short revents = 0;
        const castle::status waited = castle::io::fd::wait_fd(slot.uart.native_handle(), castle::io::fd::poll_write,
                                                              static_cast<int>(remaining.count()), revents);
        if ((waited != castle::status::ok) && (waited != castle::status::system_call_error))
        {
            return waited;
        }
    #endif
    }
    return castle::status::ok;
#endif
}
} // namespace hal
} // namespace gnss
