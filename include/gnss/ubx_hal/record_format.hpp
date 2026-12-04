/**
 * @file record_format.hpp
 * @brief Path helpers and chunk sizing for raw receiver recordings (one file per port).
 *
 * File `<prefix>.port<N>.rec` contains the exact byte stream received from the u-blox GNSS
 * chipset (raw UBX frames and/or NMEA sentences, with no custom file or chunk headers),
 * matching standard u-blox `.rec` / `.ubx` captures.
 */
#ifndef GNSS_HAL_RECORD_FORMAT_HPP
#define GNSS_HAL_RECORD_FORMAT_HPP

#include "gnss/common/types.hpp"
#include "gnss/config/service_config.hpp"

#include "castle/core/config.hpp"
#include "castle/core/status.hpp"
#include "castle/dsa/string.hpp"
#include "castle/utility/string_builder.hpp"

#if CASTLE_USING_ZEPHYR && defined(CONFIG_FILE_SYSTEM)
    #include <zephyr/fs/fs.h>
#elif CASTLE_USING_POSIX_APIS
    #include <sys/stat.h>
    #include <unistd.h>
#endif
namespace gnss
{
namespace hal
{
namespace record_format
{

/** @brief Maximum byte size of one SPSC capture slot in `hal::recorder` (`1024 B`). */
static constexpr castle::size_type max_chunk = 1024U;

/** @brief Fixed-capacity string buffer holding a resolved `<prefix>.port<N>.rec` path (`160 B`). */
using path_type = castle::dsa::string<160U>;

/**
 * @brief Formats the canonical per-port recording/replay filename `<prefix>.port<port>.rec`.
 *
 * @param prefix Base path prefix (e.g. `"/tmp/gnss_record"`).
 * @param port Logical UART port index (`0` or `1`).
 * @param[out] output Receives the formatted file path on success.
 * @return `castle::status::ok`, or `castle::status::out_of_range` if the resulting path exceeds `path_type` capacity.
 */
inline castle::status make_path(const config::path_string& prefix, port_index port, path_type& output) noexcept
{
    castle::string_builder<160U> text;
    text.build(prefix, ".port", port, ".rec");
    if (text.truncated())
    {
        return castle::status::out_of_range;
    }
    return output.assign(text.view());
}

/**
 * @brief Checks whether `path` exists, refers to a regular non-directory file, and is readable.
 *
 * Uses `stat()` + `access(R_OK)` on POSIX and `fs_stat()` on Zephyr RTOS (`CONFIG_FILE_SYSTEM`).
 *
 * @param path Null-terminated filesystem path to probe.
 * @return `true` if `path` is a readable regular file; `false` otherwise.
 */
inline bool is_readable_file(const char* path) noexcept
{
#if CASTLE_USING_ZEPHYR && defined(CONFIG_FILE_SYSTEM)
    struct fs_dirent info{};
    return (path != nullptr) && (fs_stat(path, &info) == 0) && (info.type == FS_DIR_ENTRY_FILE);
#elif CASTLE_USING_POSIX_APIS
    struct stat info{};
    return (path != nullptr) && (::stat(path, &info) == 0) && !S_ISDIR(info.st_mode)
        && (::access(path, R_OK) == 0);
#else
    static_cast<void>(path);
    return false;
#endif
}

/**
 * @brief Resolves `<prefix>.port<port>.rec` if readable, falling back to `prefix` as a direct file
 *        path when `allow_direct_file` is `true`.
 *
 * @param prefix Recording prefix or direct `.rec`/`.ubx` file path.
 * @param port Logical UART port index.
 * @param[out] output Receives the verified readable file path.
 * @param allow_direct_file When `true`, accepts `prefix` verbatim if `<prefix>.port<port>.rec` does not exist.
 * @return `ok` if a readable file was resolved, `not_found` if absent/unreadable, or `out_of_range`.
 */
inline castle::status resolve_replay_path(const config::path_string& prefix, port_index port,
                                          path_type& output, bool allow_direct_file) noexcept
{
    const castle::status built = make_path(prefix, port, output);
    if ((built == castle::status::ok) && is_readable_file(output.c_str()))
    {
        return castle::status::ok;
    }
    path_type direct{};
    if (allow_direct_file && (direct.assign(prefix.view()) == castle::status::ok)
        && is_readable_file(direct.c_str()))
    {
        output = direct;
        return castle::status::ok;
    }
    return (built == castle::status::ok) ? castle::status::not_found : built;
}

/**
 * @brief Convenience overload resolving `<prefix>.port<port>.rec` and allowing direct-file fallback
 *        on `control_port` (`0U`).
 *
 * @param prefix Recording prefix or direct `.rec`/`.ubx` file path.
 * @param port Logical UART port index.
 * @param[out] output Receives the verified readable file path.
 * @return `ok` if resolved, `not_found`, or `out_of_range`.
 */
inline castle::status resolve_replay_path(const config::path_string& prefix, port_index port,
                                          path_type& output) noexcept
{
    return resolve_replay_path(prefix, port, output, port == control_port);
}

} // namespace record_format
} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_RECORD_FORMAT_HPP
