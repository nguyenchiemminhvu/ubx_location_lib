/**
 * @file log.hpp
 * @brief Allocation-free line logger built on castle::string_builder.
 *
 * Every line is assembled in a fixed-capacity builder and emitted with one writev() call, so
 * lines from concurrent threads never interleave. A line that does not fit is sealed with "..."
 * by the builder. Logging must stay off the UART receive threads' hot path for anything that is
 * produced at message rate: consumers log from their own event-handler threads.
 */
#ifndef GNSS_COMMON_LOG_HPP
#define GNSS_COMMON_LOG_HPP

#include "gnss/common/types.hpp"
#include "gnss/config/build_config.hpp"

#include "castle/core/config.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/utility/string_builder.hpp"
#include "castle_ext/codecs/hex.hpp"

#include <stdint.h>
#if CASTLE_USING_ZEPHYR
    #include <zephyr/sys/printk.h>
#elif CASTLE_USING_POSIX_APIS
    #include <sys/uio.h>
    #include <unistd.h>
#endif
namespace gnss
{
namespace log
{

/**
 * @brief Severity levels supported by the service logger, ordered from most verbose to most critical.
 */
enum class level : uint8_t
{
    debug = 0U,   /**< Verbose diagnostic trace (raw TX/RX previews, ACK/NAK frames). */
    info = 1U,    /**< Normal lifecycle transitions, synced keys, and consumer data logs. */
    warning = 2U, /**< Recoverable anomalies (baud mismatch, DTC activation, retry backoff). */
    error = 3U    /**< Hard failures (device/file open error, unrecoverable config parse error). */
};

/**
 * @brief Process-wide atomic minimum log severity threshold.
 *
 * Initialized from `GNSS_CFG_LOG_LEVEL` (clamped to `info` if out of range). Messages with severity
 * strictly below `g_threshold` are dropped before `line_builder` formatting runs.
 */
inline castle::atomic<uint8_t> g_threshold{
    static_cast<uint8_t>((GNSS_CFG_LOG_LEVEL <= 3U) ? GNSS_CFG_LOG_LEVEL : 1U)};

/**
 * @brief Updates the process-wide minimum log severity threshold at runtime.
 *
 * Thread-safe (`memory_order_relaxed` store).
 *
 * @param value New minimum severity level to emit.
 */
inline void set_threshold(level value) noexcept
{
    g_threshold.store(static_cast<uint8_t>(value), castle::memory_order_relaxed);
}

/**
 * @brief Checks whether a log message of severity `value` passes the active threshold filter.
 *
 * Thread-safe (`memory_order_relaxed` load).
 *
 * @param value Severity level to test.
 * @return `true` if `value >= g_threshold`; `false` otherwise.
 */
inline bool enabled(level value) noexcept
{
    return static_cast<uint8_t>(value) >= g_threshold.load(castle::memory_order_relaxed);
}

/**
 * @brief Stack-allocated `"0x..."` hexadecimal formatter compatible with `castle::string_builder`.
 *
 * Formats the least-significant `bytes` (1..4) of a 32-bit unsigned integer in big-endian uppercase
 * hex without dynamic memory allocation or `snprintf`.
 */
class hex
{
public:
    /**
     * @brief Formats `value` as `"0x"` followed by `2 * min(bytes, 4)` uppercase hex digits.
     *
     * @param value Unsigned integer value to render.
     * @param bytes Number of least-significant bytes to encode (clamped to `[1, 4]`, default `1`).
     */
    explicit hex(uint32_t value, castle::size_type bytes = 1U) noexcept
    {
        uint8_t raw[4U] = {};
        const castle::size_type count = (bytes > 4U) ? 4U : bytes;
        // Extract the requested least-significant bytes in big-endian order for human-readable hex.
        for (castle::size_type i = 0U; i < count; ++i)
        {
            raw[i] = static_cast<uint8_t>(value >> (8U * (count - 1U - i)));
        }
        text_[0U] = '0';
        text_[1U] = 'x';
        castle::size_type written = 0U;
        static_cast<void>(castle::codecs::hex_encode(raw, count, &text_[2U], sizeof(text_) - 2U, written, true));
        size_ = written + 2U;
    }

    /**
     * @brief Returns a non-owning view over the formatted `"0x..."` buffer.
     *
     * Consumed automatically by `castle::string_builder::append()`.
     *
     * @return String view over the valid characters in `text_`.
     */
    castle::dsa::string_view view() const noexcept
    {
        return castle::dsa::string_view(text_, size_);
    }

private:
    char text_[10U] = {};          /**< `"0x"` + up to 8 hex digits (`"0xFFFFFFFF"`). */
    castle::size_type size_ = 0U;  /**< Number of valid characters stored in `text_`. */
};

/** @brief Maximum byte capacity of a single formatted log line (excluding the trailing newline). */
static constexpr castle::size_type line_capacity = 512U;

/** @brief Fixed-capacity string builder type used to assemble one log line on the stack. */
using line_builder = castle::string_builder<line_capacity>;

namespace detail
{

/**
 * @brief Maps a `log::level` to its single-character prefix badge (`'D'`, `'I'`, `'W'`, `'E'`).
 *
 * @param value Severity level to convert.
 * @return Single uppercase ASCII character representing `value`.
 */
inline char level_letter(level value) noexcept
{
    switch (value)
    {
        case level::debug:
        {
            return 'D';
        }
        case level::info:
        {
            return 'I';
        }
        case level::warning:
        {
            return 'W';
        }
        case level::error:
        {
            break;
        }
    }
    return 'E';
}

/**
 * @brief Appends unsigned integer `value` right-aligned in `width` columns padded with `fill`.
 *
 * If `value` has at least `width` decimal digits, it is appended in full without truncation.
 *
 * @param[in,out] line Destination string builder.
 * @param value Unsigned integer to render in base 10.
 * @param width Minimum field width in characters.
 * @param fill Leading pad character (e.g. `' '` or `'0'`).
 */
inline void append_padded(line_builder& line, uint64_t value, castle::size_type width, char fill) noexcept
{
    castle::size_type digits = 1U;
    for (uint64_t rest = value / 10U; rest != 0U; rest /= 10U)
    {
        ++digits;
    }
    for (castle::size_type i = digits; i < width; ++i)
    {
        line.append(fill);
    }
    line.append(value);
}

/**
 * @brief Appends the standard `"[ssssss.mmm] L tag: "` header to `line` using monotonic time.
 *
 * @param[in,out] line Destination string builder.
 * @param value Log severity level.
 * @param tag Null-terminated component/subsystem identifier string.
 */
inline void append_prefix(line_builder& line, level value, const char* tag) noexcept
{
    const int64_t now_ms = monotonic_now().count();
    const uint64_t total = (now_ms < 0) ? 0U : static_cast<uint64_t>(now_ms);
    line.append('[');
    append_padded(line, total / 1000U, 6U, ' ');
    line.append('.');
    append_padded(line, total % 1000U, 3U, '0');
    line.append("] ");
    line.append(level_letter(value));
    line.append(' ');
    line.append(tag);
    line.append(": ");
}

/**
 * @brief Emits a completed log line atomically to the platform console with a trailing newline.
 *
 * On POSIX, uses scatter-gather `writev()` combining the line buffer and `'\n'` in a single system
 * call so concurrent threads never interleave partial lines; warnings/errors route to `STDERR_FILENO`
 * and debug/info route to `STDOUT_FILENO`. On Zephyr RTOS, delegates to `printk()`.
 *
 * @param line Assembled log line without trailing newline.
 * @param value Severity level used to select stdout vs stderr on POSIX.
 */
inline void emit(const line_builder& line, level value) noexcept
{
#if CASTLE_USING_ZEPHYR
    static_cast<void>(value);
    printk("%s\n", line.c_str());
#elif CASTLE_USING_POSIX_APIS
    char newline = '\n';
    struct iovec parts[2U];
    parts[0U].iov_base = const_cast<char*>(line.c_str());
    parts[0U].iov_len = line.size();
    parts[1U].iov_base = &newline;
    parts[1U].iov_len = 1U;
    const int fd = (value >= level::warning) ? STDERR_FILENO : STDOUT_FILENO;
    if (::writev(fd, parts, 2) < 0)
    {
        // Nowhere left to report a failing console; the line is dropped.
        return;
    }
#else
    static_cast<void>(line);
    static_cast<void>(value);
#endif
}
} // namespace detail

/**
 * @brief Formats `args...` after a `"[seconds.millis] L tag: "` prefix and emits one atomic line.
 *
 * Discards the call immediately at zero formatting cost when `value` is below `g_threshold`.
 * Safe to call concurrently from any normal thread context (not async-signal-safe).
 *
 * @tparam Args Variadic types supported by `castle::string_builder::build()`.
 * @param value Severity level of the message.
 * @param tag Short subsystem tag (e.g. `"hal"`, `"ubx-ctrl"`).
 * @param args Values to concatenate into the log message body.
 */
template <typename... Args>
void write(level value, const char* tag, const Args&... args) noexcept
{
    if (!enabled(value))
    {
        return;
    }
    line_builder line;
    detail::append_prefix(line, value, tag);
    line.build(args...);
    detail::emit(line, value);
}

/**
 * @brief Emits a `level::debug` log line when debug logging is enabled.
 *
 * @tparam Args Variadic types supported by `castle::string_builder::build()`.
 * @param tag Short subsystem tag.
 * @param args Values to concatenate into the log message body.
 */
template <typename... Args>
void debug(const char* tag, const Args&... args) noexcept
{
    write(level::debug, tag, args...);
}

/**
 * @brief Emits a `level::info` log line when info logging is enabled.
 *
 * @tparam Args Variadic types supported by `castle::string_builder::build()`.
 * @param tag Short subsystem tag.
 * @param args Values to concatenate into the log message body.
 */
template <typename... Args>
void info(const char* tag, const Args&... args) noexcept
{
    write(level::info, tag, args...);
}

/**
 * @brief Emits a `level::warning` log line when warning logging is enabled.
 *
 * @tparam Args Variadic types supported by `castle::string_builder::build()`.
 * @param tag Short subsystem tag.
 * @param args Values to concatenate into the log message body.
 */
template <typename... Args>
void warning(const char* tag, const Args&... args) noexcept
{
    write(level::warning, tag, args...);
}

/**
 * @brief Emits a `level::error` log line when error logging is enabled.
 *
 * @tparam Args Variadic types supported by `castle::string_builder::build()`.
 * @param tag Short subsystem tag.
 * @param args Values to concatenate into the log message body.
 */
template <typename... Args>
void error(const char* tag, const Args&... args) noexcept
{
    write(level::error, tag, args...);
}

/**
 * @brief Converts a `castle::status` code into a concise static string token for diagnostics.
 *
 * @param value Status code returned by a Castle or GNSS operation.
 * @return Null-terminated static ASCII name of `value` (`"error"` for unrecognized codes).
 */
inline const char* to_string(castle::status value) noexcept
{
    switch (value)
    {
        case castle::status::ok: { return "ok"; }
        case castle::status::full: { return "full"; }
        case castle::status::empty: { return "empty"; }
        case castle::status::out_of_range: { return "out_of_range"; }
        case castle::status::not_found: { return "not_found"; }
        case castle::status::not_configured: { return "not_configured"; }
        case castle::status::invalid_config: { return "invalid_config"; }
        case castle::status::invalid_argument: { return "invalid_argument"; }
        case castle::status::system_call_error: { return "system_call_error"; }
        case castle::status::time_out: { return "time_out"; }
        case castle::status::parse_error: { return "parse_error"; }
        case castle::status::protocol_error: { return "protocol_error"; }
        case castle::status::unsupported: { return "unsupported"; }
        case castle::status::invalid_state: { return "invalid_state"; }
        case castle::status::unavailable: { return "unavailable"; }
        default: { break; }
    }
    return "error";
}

} // namespace log
} // namespace gnss

#endif // GNSS_COMMON_LOG_HPP
