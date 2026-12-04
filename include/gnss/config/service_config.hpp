/**
 * @file service_config.hpp
 * @brief Configuration nodes of the service graph (one plain struct per consumer).
 *
 * Every struct is default-constructed by the object graph with production defaults and is
 * handed to its component as `const&` (`init_with<>`). Components keep the reference, so the
 * host may override fields after constructing the service and before calling start().
 * Strings are owned fixed-capacity buffers because Castle's UART and GPIO configs borrow paths.
 */
#ifndef GNSS_CONFIG_SERVICE_CONFIG_HPP
#define GNSS_CONFIG_SERVICE_CONFIG_HPP

#include "gnss/common/types.hpp"
#include "gnss/config/build_config.hpp"

#include "castle/dsa/array.hpp"
#include "castle/dsa/string.hpp"
#include "castle/dsa/string_view.hpp"
#include "castle/units/angle.hpp"
#include "castle/units/distance.hpp"
#include "castle_ext/protocols/ubx/ubx_config.hpp"
#include <stdint.h>

namespace gnss
{
namespace config
{

/**
 * @brief Owned fixed-capacity string buffer for filesystem paths and Zephyr device specifiers.
 *
 * Sized to 128 bytes so `castle::io::uart` and `castle::io::gpio` handles can safely borrow stable
 * null-terminated `c_str()` pointers for the lifetime of the `location_service` object graph.
 */
using path_string = castle::dsa::string<128U>;

namespace detail
{

/**
 * @brief Initializes a `path_string` from a build-config C-string, treating `""` and `"none"` as disabled.
 *
 * Allows build recipes (`CMake`, Yocto, Kconfig) to pass `"none"` or an empty string to disable
 * file-backed or device-backed endpoints cleanly.
 *
 * @param[out] target Destination fixed-capacity path string.
 * @param text Nullable null-terminated default path token from `GNSS_CFG_*`.
 */
inline void assign_default_path(path_string& target, const char* text) noexcept
{
    if ((text == nullptr) || (text[0U] == '\0')
        || (castle::dsa::string_view(text) == castle::dsa::string_view("none")))
    {
        target.clear();
        return;
    }
    static_cast<void>(target.assign(text));
}

} // namespace detail


/**
 * @brief Compile-time serial transport strategy for `hal::gnss_transport`.
 */
enum class transport_mode : uint8_t
{
    /** @brief Hardware / OS native UART (`zephyr_uart` on Zephyr, `linux_uart` on POSIX). */
    uart = GNSS_TRANSPORT_MODE_UART,
    /** @brief Simulation PTY slave consumer reusing `castle::io::uart::linux_uart`. */
    pty_slave = GNSS_TRANSPORT_MODE_PTY_SLAVE,
    /** @brief Simulation PTY master allocator using `castle::io::pty::pty`. */
    pty_master = GNSS_TRANSPORT_MODE_PTY_MASTER
};
/**
 * @brief Configuration of a single host-side UART endpoint connected to the GNSS receiver.
 *
 * A port is considered inactive when `enabled` is `false` or `device` is empty (unless replay mode
 * supplies a `.rec` file for an enabled port).
 */
struct port_config
{
    bool enabled = true;            /**< Master enable switch for this UART port. */
    path_string device{};           /**< POSIX tty path (e.g. `"/dev/ttyS3"`) or Zephyr device/chosen name. */
    uint32_t baud_rate = 115200U;   /**< Configured nominal line speed in bits per second [bps]. */
};

/**
 * @brief Configuration node for `hal::gnss_transport`, `hal::port_receiver`, and `hal::recorder`.
 *
 * Defines physical UART endpoints (`ports[0]` is `control_port`), non-blocking I/O timeouts,
 * auto-baud detection timing, and raw `.rec` recording/replay parameters.
 */
struct transport_config
{
    /** @brief Active compile-time serial transport strategy. */
    static constexpr transport_mode mode = static_cast<transport_mode>(GNSS_CFG_TRANSPORT_MODE);

    /** @brief Seeds port endpoints, baud rates, and record/replay prefixes from `GNSS_CFG_*` macros. */
    transport_config() noexcept
    {
        ports[0U].enabled = (GNSS_CFG_ENABLE_UART1 != 0);
        detail::assign_default_path(ports[0U].device, GNSS_CFG_UART0_DEVICE);
        ports[0U].baud_rate = static_cast<uint32_t>(GNSS_CFG_UART0_BAUD);
        ports[1U].enabled = (GNSS_CFG_ENABLE_UART2 != 0);
        detail::assign_default_path(ports[1U].device, GNSS_CFG_UART1_DEVICE);
        ports[1U].baud_rate = static_cast<uint32_t>(GNSS_CFG_UART1_BAUD);
        detail::assign_default_path(record_prefix, GNSS_CFG_RECORD_PREFIX);
        detail::assign_default_path(replay_prefix, GNSS_CFG_REPLAY_PREFIX);
    }

    castle::dsa::array<port_config, max_ports> ports{}; /**< Per-port UART endpoint settings (`0` = control, `1` = aux). */
    bool chip_control_enabled = (GNSS_CFG_ENABLE_CHIP_CONTROL != 0); /**< False: disallow outbound UART TX writes. */
    milliseconds write_timeout{200};                 /**< Bound for one command write on a non-blocking UART. */
    milliseconds reopen_backoff{1000};               /**< Delay between failed open attempts of a port. */
    milliseconds poll_timeout{100};                  /**< Receive-loop wake-up period (stop/suspend latency). */
    bool auto_baud = (GNSS_CFG_AUTO_BAUD != 0);      /**< Hunt the receiver's baud rate when bytes never parse. */
    milliseconds baud_detect_window{2000};           /**< Window without a valid frame before trying next rate. */
    bool record_enabled = (GNSS_CFG_ENABLE_RECORD != 0); /**< False: disable raw UART stream recording. */
    path_string record_prefix{};                     /**< Default prefix `<prefix>.port<N>.rec` for recording. */
    bool record_on_boot = (GNSS_CFG_RECORD_ON_BOOT != 0); /**< Start recording automatically during init(). */
    bool replay_enabled = (GNSS_CFG_ENABLE_REPLAY != 0); /**< False: disable raw `.rec` stream replay. */
    path_string replay_prefix{};                     /**< Default prefix `<prefix>.port<N>.rec` for replay. */
    bool replay_on_boot = (GNSS_CFG_REPLAY_ON_BOOT != 0); /**< Start in replay mode automatically during init(). */
    bool replay_loop = (GNSS_CFG_REPLAY_LOOP != 0);  /**< Restart the replay at end of file. */
    uint32_t replay_bytes_per_second = static_cast<uint32_t>(GNSS_CFG_REPLAY_BPS); /**< 0 = max_bandwidth. */
};

/**
 * @brief Configuration node for `hal::ubx_controller` (boot-time UBX sync and chip commands).
 */
struct controller_config
{
    /** @brief Seeds `config_file` from `GNSS_CFG_UBX_CONFIG_FILE`. */
    controller_config() noexcept
    {
        detail::assign_default_path(config_file, GNSS_CFG_UBX_CONFIG_FILE);
    }

    bool enabled = (GNSS_CFG_ENABLE_CHIP_CONTROL != 0); /**< False: disable config sync and outbound UBX commands. */
    path_string config_file{};                          /**< Path to desired u-blox INI key-value configuration file. */
    uint8_t valset_layers = static_cast<uint8_t>(GNSS_CFG_VALSET_LAYERS); /**< `UBX-CFG-VALSET` layer mask (`1`=RAM, `2`=BBR, `4`=Flash). */
    milliseconds settle_delay{300};       /**< Wait before the first request of an attempt. */
    milliseconds response_timeout{2000};   /**< Window for the CFG-VALGET response. */
    milliseconds ack_timeout{2000};        /**< Window for the CFG-VALSET acknowledgement. */
    milliseconds retry_delay{3000};       /**< Delay before retrying a failed synchronization. */
    bool poll_version = true;             /**< Poll UBX-MON-VER at every synchronization. */
    bool force_write = (GNSS_CFG_FORCE_WRITE != 0);   /**< Skip CFG-VALGET, write every key. */
    bool sync_enabled = (GNSS_CFG_SYNC_ENABLED != 0); /**< False: skip reading config_file and sending UBX config. */
};

/**
 * @brief Configuration node for `hal::gnss_hal` and `hal::reset_line` recovery timings and GPIO.
 */
struct recovery_config
{
    /** @brief Seeds `reset_gpio` from `GNSS_CFG_RESET_GPIO`. */
    recovery_config() noexcept
    {
        detail::assign_default_path(reset_gpio, GNSS_CFG_RESET_GPIO);
    }

    bool chip_control_enabled = (GNSS_CFG_ENABLE_CHIP_CONTROL != 0); /**< False: disable L2/L3 chip reset recovery and RESET_N GPIO. */
    path_string reset_gpio{};                                        /**< Sysfs GPIO value path or Zephyr devicetree reset alias. */
    bool reset_assert_high = (GNSS_CFG_RESET_ASSERT_HIGH != 0);      /**< RESET_N default active-low: 0 -> wait -> 1. */
    milliseconds reset_pulse{150};                                   /**< Duration to hold `RESET_N` asserted during L3 reset. */
    milliseconds boot_settle{1000};       /**< Receiver boot time after a reset before talking to it. */
    milliseconds status_period{200};      /**< hal_status publication period. */
};

/**
 * @brief Configuration node for `service::diagnostic` link/PVT health monitoring and escalation.
 */
struct diagnostic_config
{
    bool enabled = (GNSS_CFG_ENABLE_DIAGNOSTIC != 0);                        /**< False: disable health checks and recovery dispatch. */
    milliseconds level1_after{static_cast<int64_t>(GNSS_CFG_DIAG_L1_SEC) * 1000}; /**< Silence or missing-PVT threshold for L1 UART reopen. */
    milliseconds level2_after{static_cast<int64_t>(GNSS_CFG_DIAG_L2_SEC) * 1000}; /**< Stall threshold for L2 `CFG-RST` cold start. */
    milliseconds level3_after{static_cast<int64_t>(GNSS_CFG_DIAG_L3_SEC) * 1000}; /**< Stall threshold for L3 hardware `RESET_N` pulse. */
    milliseconds evaluate_period{100};                                       /**< Tick-driven diagnostic evaluation interval. */
};

/**
 * @brief Configuration node for `service::waypoint_list` breadcrumb ("pearl") recording and CSV persistence.
 */
struct waypoint_list_config
{
    /** @brief Seeds `persist_file` from `GNSS_CFG_WAYPOINT_FILE`. */
    waypoint_list_config() noexcept
    {
        detail::assign_default_path(persist_file, GNSS_CFG_WAYPOINT_FILE);
    }

    bool enabled = (GNSS_CFG_ENABLE_WAYPOINT_LIST != 0);                     /**< False: disable waypoint recording and queries. */
    port_index source_port = static_cast<port_index>(GNSS_CFG_WAYPOINT_PORT); /**< Receiver port index whose `location` fixes feed the list. */
    castle::units::meters<double> min_distance{static_cast<double>(GNSS_CFG_WAYPOINT_DISTANCE_M)}; /**< Minimum WGS-84 distance to record a pearl unconditionally. */
    castle::units::degrees<double> min_heading_change{0.0};  /**< 0 disables the heading criterion. */
    castle::units::meters<double> min_turn_distance{10.0};   /**< Minimum distance for a heading-change pearl. */
    path_string persist_file{};                               /**< Empty disables persistence. */
    uint32_t persist_period_ticks = 1000U;                    /**< 10 s at a 10 ms tick. */
};

/**
 * @brief Configuration node for `service::statistic` runtime CPU, memory, jitter, and top-k telemetry.
 */
struct statistic_config
{
    bool enabled = (GNSS_CFG_ENABLE_STATISTIC != 0);                              /**< False: compile-time/graph-level disable of telemetry threads. */
    bool enabled_on_boot = (GNSS_CFG_STATISTIC_ON_BOOT != 0);                     /**< True: start active telemetry collection automatically in `init()`. */
    milliseconds report_period{static_cast<int64_t>(GNSS_CFG_STATISTIC_REPORT_MS)}; /**< Interval between published/logged telemetry summaries. */
    milliseconds cpu_sample_period{static_cast<int64_t>(GNSS_CFG_STATISTIC_CPU_PERIOD_MS)}; /**< Sampling period for `gnss_perf_mon` CPU/memory snapshots. */
    milliseconds expected_pvt_period{static_cast<int64_t>(GNSS_CFG_STATISTIC_PVT_PERIOD_MS)}; /**< Nominal PVT epoch interval (`0` = auto-detect from `iTOW`). */
};

/**
 * @brief Configuration node for `service::china_service` mainland China datum transformation.
 */
struct china_config
{
    bool enabled = (GNSS_CFG_CHINA_SHIFT != 0); /**< True: shift WGS-84 positions inside mainland China to GCJ-02. */
};

/**
 * @brief Configuration node for `service::location_logger` asynchronous data-store field logging.
 */
struct logger_config
{
    bool enabled = (GNSS_CFG_ENABLE_LOCATION_LOGGER != 0); /**< True: subscribe to all store slots and log decoded records. */
};

/**
 * @brief Configuration node for `service::remote_config` runtime UBX configuration control.
 */
struct remote_config_config
{
    bool enabled = (GNSS_CFG_ENABLE_REMOTE_CONFIG != 0); /**< True: accept and dispatch remote UBX configuration updates. */
    uint8_t valset_layers = static_cast<uint8_t>(GNSS_CFG_VALSET_LAYERS); /**< Default `UBX-CFG-VALSET` layer mask (`1`=RAM, `2`=BBR, `4`=Flash). */
    bool reject_unknown_keys = (GNSS_CFG_REMOTE_CONFIG_REJECT_UNKNOWN_KEYS != 0); /**< False: ignore unbound non-GNSS keys; true: abort batch on unrecognized JSON/XML keys. */
};
} // namespace config
} // namespace gnss

#endif // GNSS_CONFIG_SERVICE_CONFIG_HPP
