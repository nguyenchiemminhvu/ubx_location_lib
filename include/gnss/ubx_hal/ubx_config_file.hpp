/**
 * @file ubx_config_file.hpp
 * @brief Loads the desired receiver configuration (`/etc/ubx_config.cfg`) into a fixed map.
 *
 * Format: one `KEY = VALUE` per line, no sections, `#`/`;` comments. A key is either a u-blox
 * key name as used by the gnss_wrapper_poc ini (`uart1_baudrate`, also `CFG-UART1-BAUDRATE`) or a
 * key ID in decimal or `0x` hexadecimal. Values are decimal or `0x` hexadecimal; negative values
 * are accepted for signed keys. The value width follows the key's size code. Parsing uses
 * castle::serialization::ini, names resolve through castle's UBX key table.
 */
#ifndef GNSS_HAL_UBX_CONFIG_FILE_HPP
#define GNSS_HAL_UBX_CONFIG_FILE_HPP

#include "castle/core/status.hpp"
#include "castle/dsa/string_view.hpp"
#include "castle/dsa/vector.hpp"
#include "castle_ext/protocols/ubx/messages/detail/cfg_data.hpp"
#include "castle_ext/protocols/ubx/ubx.hpp"
#include "castle_ext/protocols/ubx/ubx_config.hpp"

namespace gnss
{
namespace hal
{

/**
 * @brief Stateless loader and width-masking helper for u-blox generation-9/10 INI configuration files.
 *
 * Reads key-value pairs into a fixed-capacity `entries` vector with zero heap allocation, resolving
 * symbolic u-blox key names (`uart1_baudrate`, `CFG-UART1-BAUDRATE`) or numeric 32-bit key IDs and
 * deduplicating repeated keys in file order (last value wins).
 */
class ubx_config_file
{
public:
    /** @brief Maximum number of deduplicated configuration keys (`128` = two 64-key UBX transactions). */
    static constexpr castle::size_type max_entries = 2U * castle::protocols::ubx::messages::CFG_MAX_KEYS;
    /** @brief Maximum supported INI file size in bytes (`8 KiB`) read onto the controller stack. */
    static constexpr castle::size_type max_file_size = 8192U;

    /** @brief Single `(key_id, config_value)` pair suitable for `UBX-CFG-VALSET`. */
    using entry = castle::protocols::ubx::config::config_entry;
    /** @brief Fixed-capacity list of parsed configuration entries. */
    using entries = castle::dsa::vector<entry, max_entries>;

    /**
     * @brief Reads and parses the INI file at `path` into `output` (cleared on entry).
     *
     * Logs detailed file, line/column syntax, unknown-key, or out-of-range diagnostics via `gnss::log`.
     *
     * @param path Null-terminated filesystem path to the desired u-blox `.cfg` file.
     * @param[out] output Destination vector populated with deduplicated `(key_id, value)` entries.
     * @return `ok` on success, `out_of_range` if the file exceeds `max_file_size`, `parse_error` on
     *         syntax/key/value errors, `invalid_config` on invalid key size code, `full` if unique
     *         keys exceed `max_entries`, or file-open error status.
     */
    static castle::status load(const char* path, entries& output) noexcept;

    /**
     * @brief Truncates `raw` to the active bit/byte width encoded in bits `[28..30]` of `key_id`.
     *
     * Ensures signed negative integers parsed as 64-bit two's-complement compare and serialize
     * identically to 1-, 2-, or 4-byte `CFG-VALGET` wire values.
     *
     * @param key_id 32-bit u-blox configuration key ID encoding storage size.
     * @param raw Unmasked 64-bit integer representation.
     * @return `raw` masked to `value_byte_size(key_id)` bytes (unmodified for 8-byte or unknown width).
     */
    static uint64_t mask_to_width(uint32_t key_id, uint64_t raw) noexcept;

    /**
     * @brief Resolves a symbolic u-blox key name (`uart1_baudrate`, `CFG-UART1-BAUDRATE`) or
     *        decimal/`0x`-hex integer token into its 32-bit key ID.
     *
     * @param text Trimmed key name or numeric ID token.
     * @param[out] key_id Resolved 32-bit u-blox configuration key identifier.
     * @return `true` when recognized and within 32-bit range; `false` otherwise.
     */
    static bool parse_key(castle::dsa::string_view text, uint32_t& key_id) noexcept;

    /**
     * @brief Parses an unsigned decimal, signed negative decimal, or `0x`-hex integer token into
     *        its raw 64-bit two's-complement bit pattern.
     *
     * @param text Trimmed numeric token.
     * @param[out] raw Decoded 64-bit value bits on success.
     * @return `true` on valid integer syntax and range; `false` otherwise.
     */
    static bool parse_number(castle::dsa::string_view text, uint64_t& raw) noexcept;

    /**
     * @brief Validates `key_id`'s size code and constructs a width-masked `entry`.
     *
     * @param key_id 32-bit u-blox configuration key ID.
     * @param value Raw or typed `config_value` to mask to `value_byte_size(key_id)`.
     * @param[out] out Populated `(key_id, masked_value)` pair on success.
     * @return `ok` on valid key size code, or `invalid_argument` when `value_byte_size(key_id) == 0`.
     */
    static castle::status make_entry(uint32_t key_id,
                                     castle::protocols::ubx::config::config_value value,
                                     entry& out) noexcept;

    /**
     * @brief Validates, width-masks, and inserts or overwrites `(key_id, value)` in `list`
     *        (last value for a repeated `key_id` wins without growing `list`).
     *
     * @tparam Capacity Fixed capacity of `list`.
     * @param[in,out] list Destination `config_entry` vector.
     * @param key_id 32-bit u-blox configuration key ID.
     * @param value Desired configuration value.
     * @return `ok` on success, `invalid_argument` on unknown key size code, or `full` if `list` is full.
     */
    template <castle::size_type Capacity>
    static castle::status upsert(castle::dsa::vector<entry, Capacity>& list,
                                 uint32_t key_id,
                                 castle::protocols::ubx::config::config_value value) noexcept
    {
        entry item{};
        const castle::status valid = make_entry(key_id, value, item);
        if (valid != castle::status::ok)
        {
            return valid;
        }
        for (entry& existing : list)
        {
            if (existing.key_id == key_id)
            {
                existing.value = item.value;
                return castle::status::ok;
            }
        }
        return list.push_back(item);
    }
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_UBX_CONFIG_FILE_HPP
