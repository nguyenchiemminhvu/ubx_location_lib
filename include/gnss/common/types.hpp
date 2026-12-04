/**
 * @file types.hpp
 * @brief Foundational vocabulary types shared across all `location_service` layers.
 *
 * Defines the process-wide monotonic time base, receiver UART port indexing constants, and
 * escalating hardware recovery levels used by the HAL, data store, and service features.
 */
#ifndef GNSS_COMMON_TYPES_HPP
#define GNSS_COMMON_TYPES_HPP

#include "castle/chrono/chrono.hpp"
#include "castle/core/types.hpp"

#include <stdint.h>

namespace gnss
{

/**
 * @brief Monotonic steady clock used for all internal timestamps, deadlines, and intervals.
 *
 * Backed by `CLOCK_MONOTONIC` on POSIX Linux and `k_uptime_ticks()` on Zephyr RTOS so time
 * measurements are immune to wall-clock adjustments or NTP/GNSS time jumps.
 */
using clock = castle::chrono::steady_clock;

/** @brief Point in time measured on `gnss::clock`. */
using time_point = clock::time_point;

/** @brief Signed millisecond duration used for timeouts, periods, and monotonic stamps. */
using milliseconds = castle::chrono::milliseconds;

/** @brief Signed second duration type alias from `castle::chrono`. */
using seconds = castle::chrono::seconds;

/**
 * @brief Reads the current monotonic clock value expressed in milliseconds since the steady epoch.
 *
 * Thread-safe and lock-free. Truncates sub-millisecond resolution toward zero.
 *
 * @return Elapsed monotonic duration in milliseconds since `clock` epoch.
 */
inline milliseconds monotonic_now() noexcept
{
    return castle::chrono::duration_cast<milliseconds>(clock::now().time_since_epoch());
}

/**
 * @brief Converts a `gnss::clock` time point into monotonic milliseconds since the steady epoch.
 *
 * @param point Steady-clock time point to convert.
 * @return Millisecond duration since `point`'s clock epoch.
 */
inline milliseconds to_milliseconds(time_point point) noexcept
{
    return castle::chrono::duration_cast<milliseconds>(point.time_since_epoch());
}

/** @brief Zero-based logical index of a host-facing receiver UART port (`0 .. max_ports - 1`). */
using port_index = castle::size_type;

/**
 * @brief Maximum number of UART ports exposed by a u-blox receiver to the host.
 *
 * Port 0 maps to receiver UART1 (bidirectional control + stream); Port 1 maps to receiver UART2
 * (auxiliary stream).
 */
static constexpr castle::size_type max_ports = 2U;

/**
 * @brief Logical index of the primary control UART port (`0U`).
 *
 * Outbound UBX configuration, poll, reset, and sensor-fusion commands are transmitted exclusively
 * on this port, and UBX `ACK-ACK` / `ACK-NAK` / `CFG-VALGET` responses are routed from it.
 */
static constexpr port_index control_port = 0U;

/**
 * @brief Escalating fault-recovery actions requested by `service::diagnostic` and run by `hal::gnss_hal`.
 *
 * Numerically ordered by severity so concurrent recovery requests can be coalesced via atomic
 * maximum comparison (`reopen_transport < cold_start < hardware_reset`).
 */
enum class recovery_level : uint8_t
{
    none = 0U,             /**< No recovery action requested or active. */
    reopen_transport = 1U, /**< Level 1: close and reopen all enabled host UART descriptors. */
    cold_start = 2U,       /**< Level 2: send `UBX-CFG-RST` cold start, wait boot settle, and re-sync config. */
    hardware_reset = 3U    /**< Level 3: pulse hardware `RESET_N` GPIO, wait boot settle, reopen UARTs, and re-sync. */
};

/**
 * @brief Converts a `recovery_level` enumerator to a static human-readable C-string for logging.
 *
 * @param level Recovery level value to format.
 * @return Null-terminated static string literal describing `level`.
 */
inline const char* to_string(recovery_level level) noexcept
{
    switch (level)
    {
        case recovery_level::reopen_transport:
        {
            return "L1 reopen transport";
        }
        case recovery_level::cold_start:
        {
            return "L2 cold start";
        }
        case recovery_level::hardware_reset:
        {
            return "L3 hardware reset";
        }
        case recovery_level::none:
        {
            break;
        }
    }
    return "none";
}

} // namespace gnss

#endif // GNSS_COMMON_TYPES_HPP
