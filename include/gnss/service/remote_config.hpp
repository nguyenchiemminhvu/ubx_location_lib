/**
 * @file remote_config.hpp
 * @brief Service-layer remote UBX configuration feature: typed controls + custom-bindable async JSON/XML dispatch.
 *
 * Inherits `service::feature<remote_config, ...>` without subscribing to `data::store` stream
 * slots (zero publish-path observer overhead). Its dedicated `remote_cfg` event-handler worker
 * thread drains a bounded payload queue, parses incoming JSON or XML configuration documents into
 * `.bss`-resident DOM workspaces (`castle::serialization::json` / `xml`), resolves active single- or
 * multi-layer key paths against the parsed DOM, invokes the fixed target UBX callbacks to stage
 * items into a single `config_batch`, and commits one atomic `UBX-CFG-VALSET` transaction via
 * `hal::gnss_hal::send_valset()`.
 *
 * Out of the box, every built-in `keys::*` target is bound to its default key string and fixed
 * UBX callback (`cb_constellation`, `cb_signal`, `cb_min_elevation`, ...). Custom integrations can
 * remap single-layer or multi-layer JSON/XML paths (`"configs.services.gnss.min_cno"`,
 * `"configs.services.gnss.gps@enabled"`, `"profiles[0].gnss.gps_sat"`) to any `keys::*` target at
 * runtime via `bind_key()` or `bind_keys()` without writing callback glue.
 */
#ifndef GNSS_SERVICE_REMOTE_CONFIG_HPP
#define GNSS_SERVICE_REMOTE_CONFIG_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/data/types.hpp"
#include "gnss/service/feature.hpp"
#include "gnss/ubx_hal/gnss_hal.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle/dsa/array_view.hpp"
#include "castle/dsa/string.hpp"
#include "castle/dsa/string_view.hpp"
#include "castle/dsa/vector.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"
#include "castle/utility/bitset.hpp"
#include "castle/utility/optional.hpp"
#include "castle_ext/serialization/json.hpp"
#include "castle_ext/serialization/xml.hpp"

#include <stdint.h>

namespace gnss
{
namespace service
{

namespace remote_config_types
{

/** @brief Maximum UBX key/value items staged in a single `config_batch` (`64`). */
static constexpr castle::size_type max_batch_entries = castle::protocols::ubx::messages::CFG_MAX_KEYS;
/** @brief Maximum byte length of a single queued JSON/XML configuration string. */
static constexpr castle::size_type max_payload_bytes = static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_MAX_PAYLOAD);
/** @brief Maximum queued JSON/XML configuration payloads awaiting `remote_cfg` parsing. */
static constexpr castle::size_type queue_depth = static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_QUEUE_DEPTH);
/** @brief Maximum character length of a bound custom JSON/XML key or multi-layer path. */
static constexpr castle::size_type max_key_name_length = 128U;

/**
 * @brief Serialization format of an inbound remote configuration payload string.
 */
enum class payload_format : uint8_t
{
    /** @brief Inspect leading non-whitespace byte (`'{'` -> JSON, `'<'` -> XML). */
    auto_detect = 0U,
    /** @brief Parse strictly with `castle::serialization::json`. */
    json = 1U,
    /** @brief Parse strictly with `castle::serialization::xml`. */
    xml = 2U
};

/**
 * @brief GNSS satellite constellations controllable via `CFG-SIGNAL-*_ENA`.
 */
enum class constellation : uint8_t
{
    gps = 0U,     /**< GPS (`CFG-SIGNAL-GPS_ENA`, `0x1031001F`). */
    sbas = 1U,    /**< SBAS (`CFG-SIGNAL-SBAS_ENA`, `0x10310020`). */
    galileo = 2U, /**< Galileo (`CFG-SIGNAL-GAL_ENA`, `0x10310021`). */
    beidou = 3U,  /**< BeiDou (`CFG-SIGNAL-BDS_ENA`, `0x10310022`). */
    qzss = 4U,    /**< QZSS (`CFG-SIGNAL-QZSS_ENA`, `0x10310024`). */
    glonass = 5U, /**< GLONASS (`CFG-SIGNAL-GLO_ENA`, `0x10310025`). */
    navic = 6U    /**< NavIC (`CFG-SIGNAL-NAVIC_ENA`, `0x10310026`). */
};

/**
 * @brief Individual GNSS RF signal bands controllable via `CFG-SIGNAL-*_*_ENA`.
 */
enum class signal_band : uint8_t
{
    gps_l1ca = 0U,    /**< GPS L1 C/A (`0x10310001`). */
    gps_l2c = 1U,     /**< GPS L2C (`0x10310003`). */
    gps_l5 = 2U,      /**< GPS L5 (`0x10310004`). */
    sbas_l1ca = 3U,   /**< SBAS L1 C/A (`0x10310005`). */
    gal_e1 = 4U,      /**< Galileo E1 (`0x10310007`). */
    gal_e5a = 5U,     /**< Galileo E5a (`0x10310009`). */
    gal_e5b = 6U,     /**< Galileo E5b (`0x1031000A`). */
    bds_b1i = 7U,     /**< BeiDou B1I (`0x1031000D`). */
    bds_b1c = 8U,     /**< BeiDou B1C (`0x1031000F`). */
    bds_b2i = 9U,     /**< BeiDou B2I (`0x1031000E`). */
    bds_b2a = 10U,    /**< BeiDou B2a / L5-band (`0x10310028`). */
    bds_b5 = bds_b2a, /**< Alias for BeiDou 1176.45 MHz L5/B2a band. */
    qzss_l1ca = 11U,  /**< QZSS L1 C/A (`0x10310012`). */
    qzss_l1s = 12U,   /**< QZSS L1S (`0x10310014`). */
    qzss_l2c = 13U,   /**< QZSS L2C (`0x10310015`). */
    qzss_l5 = 14U,    /**< QZSS L5 (`0x10310017`). */
    glo_l1 = 15U,     /**< GLONASS L1 OF (`0x10310018`). */
    glo_l2 = 16U,     /**< GLONASS L2 OF (`0x1031001A`). */
    navic_l5 = 17U    /**< NavIC L5 (`0x1031001D`). */
};

/** @brief Paired `(constellation, enable)` item for multi-constellation updates. */
struct constellation_toggle
{
    constellation system = constellation::gps; /**< Target GNSS constellation. */
    bool enable = true;                        /**< Desired enable state (`true` = enabled). */
};

/** @brief Paired `(signal_band, enable)` item for multi-signal updates. */
struct signal_toggle
{
    signal_band band = signal_band::gps_l1ca; /**< Target RF signal band. */
    bool enable = true;                      /**< Desired enable state (`true` = enabled). */
};

/**
 * @brief Periodic UBX output messages configurable per receiver UART port (`CFG-MSGOUT-UBX-*`).
 */
enum class ubx_output_msg : uint8_t
{
    nav_pvt = 0U,     /**< `UBX-NAV-PVT` navigation position/velocity/time solution (`0x20910007` UART1). */
    nav_sat = 1U,     /**< `UBX-NAV-SAT` tracked satellite information (`0x20910016` UART1). */
    nav_dop = 2U,     /**< `UBX-NAV-DOP` dilution of precision values (`0x20910039` UART1). */
    nav_status = 3U,  /**< `UBX-NAV-STATUS` receiver navigation status (`0x2091001B` UART1). */
    nav_sig = 4U,     /**< `UBX-NAV-SIG` per-signal tracking information (`0x20910346` UART1). */
    nav_timegps = 5U, /**< `UBX-NAV-TIMEGPS` GPS system time solution (`0x20910048` UART1). */
    nav_timeutc = 6U, /**< `UBX-NAV-TIMEUTC` UTC time solution (`0x2091005C` UART1). */
    nav_clock = 7U,   /**< `UBX-NAV-CLOCK` receiver clock bias and drift (`0x20910066` UART1). */
    nav_att = 8U,     /**< `UBX-NAV-ATT` vehicle attitude solution (`0x20910020` UART1). */
    nav_odo = 9U,     /**< `UBX-NAV-ODO` odometer distance solution (`0x2091007F` UART1). */
    tim_tp = 10U,     /**< `UBX-TIM-TP` time pulse timedata (`0x2091017E` UART1). */
    esf_ins = 11U,    /**< `UBX-ESF-INS` integrated sensor-fusion dynamics (`0x20910115` UART1). */
    esf_status = 12U, /**< `UBX-ESF-STATUS` external sensor-fusion status (`0x20910106` UART1). */
    esf_meas = 13U,   /**< `UBX-ESF-MEAS` external sensor-fusion measurements (`0x20910278` UART1). */
    esf_raw = 14U,    /**< `UBX-ESF-RAW` raw sensor measurements (`0x209102A0` UART1). */
    esf_alg = 15U,    /**< `UBX-ESF-ALG` IMU auto-alignment status (`0x20910110` UART1). */
    rxm_measx = 16U,  /**< `UBX-RXM-MEASX` satellite measurement summary (`0x20910205` UART1). */
    rxm_rawx = 17U,   /**< `UBX-RXM-RAWX` multi-GNSS raw carrier/pseudorange observables (`0x209102A5` UART1). */
    rxm_tm = 18U,     /**< `UBX-RXM-TM` time mark capture message (`0x20910611` UART1). */
    mon_io = 19U,     /**< `UBX-MON-IO` I/O subsystem byte statistics (`0x209101A6` UART1). */
    mon_txbuf = 20U,  /**< `UBX-MON-TXBUF` transmitter buffer usage (`0x2091019C` UART1). */
    mon_span = 21U,   /**< `UBX-MON-SPAN` RF spectrum analyzer data (`0x2091038C` UART1). */
    mon_sys = 22U,    /**< `UBX-MON-SYS` system runtime monitor (`0x2091069E` UART1). */
    sec_sig = 23U     /**< `UBX-SEC-SIG` signal security / jamming / spoofing status (`0x20910635` UART1). */
};

/**
 * @brief Composite sensor-fusion / dead-reckoning configuration options (`CFG-SFCORE`, `CFG-SFIMU`, `CFG-SFODO`).
 *
 * Unengaged `castle::optional` fields are left untouched in the receiver.
 */
struct sensor_fusion_options
{
    castle::optional<bool> use_sensor_fusion{};  /**< `CFG-SFCORE-USE_SF` (`0x10080001`). */
    castle::optional<bool> imu_enabled{};        /**< `CFG-SFIMU-IMU_EN` (`0x1006001D`). */
    castle::optional<bool> imu_auto_align{};     /**< `CFG-SFIMU-AUTO_MNTALG_ENA` (`0x10060027`). */
    castle::optional<bool> use_speed{};          /**< `CFG-SFODO-USE_SPEED` (`0x10070003`). */
    castle::optional<bool> use_wheel_tick_pin{}; /**< `CFG-SFODO-USE_WT_PIN` (`0x1007000F`). */
    castle::optional<bool> combine_ticks{};      /**< `CFG-SFODO-COMBINE_TICKS` (`0x10070001`). */
};

/**
 * @brief Format-agnostic view of one scalar value extracted from a JSON or XML document.
 *
 * Wraps native JSON booleans, JSON numeric tokens, and JSON/XML string slices without copying
 * or allocating memory so built-in UBX callbacks can parse both formats uniformly.
 *
 * @warning Holds a non-owning `string_view` into the active DOM arena; valid only while the
 *          originating `json::document` or `xml::document` remains unmodified.
 */
class scalar_value
{
public:
    /** @brief Source token classification. */
    enum class token_kind : uint8_t
    {
        boolean = 0U, /**< Native JSON boolean (`true` / `false`). */
        number = 1U,  /**< Native JSON numeric token. */
        text = 2U     /**< JSON string or XML text/attribute content. */
    };

    /** @brief Constructs an empty text scalar view. */
    scalar_value() noexcept = default;

    /**
     * @brief Constructs a `scalar_value` from a native JSON boolean token.
     * @param value Decoded boolean value.
     * @return `scalar_value` with `kind() == token_kind::boolean`.
     */
    static scalar_value from_bool(bool value) noexcept;

    /**
     * @brief Constructs a `scalar_value` from a native JSON number spelling.
     * @param text Raw numeric token slice (leading/trailing ASCII whitespace is trimmed).
     * @return `scalar_value` with `kind() == token_kind::number`.
     */
    static scalar_value from_number(castle::dsa::string_view text) noexcept;

    /**
     * @brief Constructs a `scalar_value` from a JSON string or XML element/attribute text slice.
     * @param text Source text slice (leading/trailing ASCII whitespace is trimmed).
     * @return `scalar_value` with `kind() == token_kind::text`.
     */
    static scalar_value from_text(castle::dsa::string_view text) noexcept;

    /** @brief Returns the source token classification (`boolean`, `number`, or `text`). */
    token_kind kind() const noexcept { return kind_; }
    /** @brief Returns the trimmed textual representation of the scalar token. */
    castle::dsa::string_view raw_text() const noexcept { return text_; }

    /**
     * @brief Converts this scalar into a boolean flag.
     *
     * Accepts native JSON booleans as well as case-insensitive text/numeric tokens
     * `"1"`, `"true"`, `"on"`, `"enable"`, `"enabled"` and `"0"`, `"false"`, `"off"`,
     * `"disable"`, `"disabled"`.
     *
     * @param[out] out Receives the parsed boolean on `status::ok`.
     * @return `ok` on success, `invalid_argument` if empty, or `parse_error` if unrecognized.
     */
    castle::status as_bool(bool& out) const noexcept;

    /**
     * @brief Converts this scalar into a signed 64-bit integer (decimal or `0x` hexadecimal).
     *
     * @param[out] out Receives the parsed signed integer on `status::ok`.
     * @return `ok` on success, `invalid_argument` if boolean/empty, `out_of_range`, or `parse_error`.
     */
    castle::status as_int64(int64_t& out) const noexcept;

    /**
     * @brief Converts this scalar into an unsigned 64-bit integer (decimal or `0x` hexadecimal).
     *
     * @param[out] out Receives the parsed unsigned integer on `status::ok`.
     * @return `ok` on success, `invalid_argument` if boolean/empty/negative, or `parse_error`.
     */
    castle::status as_uint64(uint64_t& out) const noexcept;

    /**
     * @brief Parses this scalar as an integer and validates inclusive `[min_val, max_val]` bounds.
     *
     * @tparam Int Target integral type (`int8_t`, `uint8_t`, `uint16_t`, ...).
     * @param min_val Minimum accepted value (inclusive).
     * @param max_val Maximum accepted value (inclusive).
     * @param[out] out Receives the range-checked value cast to `Int` on `status::ok`.
     * @return `ok` on success, `out_of_range` if outside `[min_val, max_val]`, or parse error status.
     */
    template <typename Int>
    castle::status as_int_range(Int min_val, Int max_val, Int& out) const noexcept
    {
        int64_t parsed = 0;
        const castle::status status = as_int64(parsed);
        if (status != castle::status::ok)
        {
            return status;
        }
        if ((parsed < static_cast<int64_t>(min_val)) || (parsed > static_cast<int64_t>(max_val)))
        {
            return castle::status::out_of_range;
        }
        out = static_cast<Int>(parsed);
        return castle::status::ok;
    }

private:
    token_kind kind_ = token_kind::text;   /**< Source token category. */
    bool bool_value_ = false;              /**< Cached value when `kind_ == token_kind::boolean`. */
    castle::dsa::string_view text_{};      /**< Non-owning trimmed view into DOM storage. */
};

/**
 * @brief Staging builder accumulating validated `(key_id, config_value)` items for one atomic `CFG-VALSET`.
 *
 * Deduplicates repeated `key_id` writes in insertion order (last value wins) via
 * `hal::ubx_config_file::upsert()` so a single transaction never transmits duplicate UBX keys.
 */
class config_batch
{
public:
    /** @brief Single `(key_id, config_value)` item staged for `UBX-CFG-VALSET`. */
    using entry = hal::ubx_controller::config_entry;
    /** @brief Width-tagged UBX configuration scalar value type. */
    using value_type = hal::ubx_controller::config_value;

    /**
     * @brief Constructs an empty batch targeting `default_layers` (`LAYERS_RAM` by default).
     * @param default_layers Initial `UBX-CFG-VALSET` storage layer bitmask (`0x01`..`0x07`).
     */
    explicit config_batch(uint8_t default_layers = castle::protocols::ubx::messages::cfg_valset<>::LAYERS_RAM) noexcept;

    /**
     * @brief Clears all staged entries and restores the target layer mask to `default_layers`.
     * @param default_layers Layer bitmask to restore for the next transaction.
     */
    void reset(uint8_t default_layers) noexcept;

    /**
     * @brief Sets the `UBX-CFG-VALSET` destination storage layer bitmask (`RAM=1`, `BBR=2`, `FLASH=4`).
     * @param layer_mask Non-zero bitwise combination of `LAYERS_RAM`, `LAYERS_BBR`, and `LAYERS_FLASH`.
     * @return `ok` on success, or `invalid_argument` if `layer_mask` is zero or contains unknown bits.
     */
    castle::status set_layers(uint8_t layer_mask) noexcept;
    /** @brief Returns the active `UBX-CFG-VALSET` storage layer bitmask. */
    uint8_t layers() const noexcept { return layers_; }
    /** @brief Returns `true` when zero UBX configuration keys are staged. */
    bool empty() const noexcept { return entries_.empty(); }
    /** @brief Returns the number of deduplicated UBX configuration keys staged. */
    castle::size_type size() const noexcept { return entries_.size(); }
    /** @brief Returns a read-only contiguous view over all staged `(key_id, value)` entries. */
    castle::dsa::array_view<const entry> entries() const noexcept;

    /**
     * @brief Width-masks and inserts or updates a numeric 32-bit UBX `key_id` in this batch.
     * @param key_id 32-bit u-blox Gen9/10 configuration key identifier.
     * @param value Configuration value matching `key_id`'s encoded size class.
     * @return `ok` on success, `invalid_argument` on invalid key size code, or `full` if at capacity.
     */
    castle::status add(uint32_t key_id, value_type value) noexcept;

    /**
     * @brief Resolves a symbolic u-blox key name (e.g. `"CFG-RATE-MEAS"`, `"uart1_baudrate"`) or
     *        numeric key ID string and stages its `(key_id, value)` pair.
     * @param key_name Symbolic u-blox key name or decimal/`0x`-hex key ID string.
     * @param value Configuration value to stage.
     * @return `ok` on success, `not_found` if `key_name` is unknown, `invalid_argument`, or `full`.
     */
    castle::status add_named(castle::dsa::string_view key_name, value_type value) noexcept;

    /**
     * @brief Stages a GNSS constellation enable/disable item (`CFG-SIGNAL-*_ENA`).
     * @param system Target satellite constellation.
     * @param enable `true` to enable tracking, `false` to disable.
     * @return `ok`, `invalid_argument`, or `full`.
     */
    castle::status set_constellation(constellation system, bool enable) noexcept;

    /**
     * @brief Stages an individual RF signal band enable/disable item (`CFG-SIGNAL-*_*_ENA`).
     * @param band Target RF signal band.
     * @param enable `true` to enable signal processing, `false` to disable.
     * @return `ok`, `invalid_argument`, or `full`.
     */
    castle::status set_signal(signal_band band, bool enable) noexcept;

    /**
     * @brief Stages the minimum satellite elevation mask (`CFG-NAVSPG-INFIL_MINELEV`, `[-90..90]` deg).
     * @param min_elev Minimum satellite elevation angle in degrees.
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_min_elevation(data::elevation_degrees min_elev) noexcept;

    /**
     * @brief Validates a requested maximum satellite elevation cap (`[-90..90]` deg).
     *
     * u-blox Gen9/10 `CFG-VALSET` exposes no upper elevation mask key: `90` deg succeeds as an
     * unconstrained no-op, while `< 90` deg logs a warning and returns `status::unsupported`.
     *
     * @param max_elev Requested maximum elevation angle in degrees.
     * @return `ok` when `max_elev == 90`, `out_of_range` outside `[-90..90]`, or `unsupported` when `< 90`.
     */
    castle::status set_max_elevation(data::elevation_degrees max_elev) noexcept;

    /**
     * @brief Stages the minimum satellite carrier-to-noise floor (`CFG-NAVSPG-INFIL_MINCNO`, `[0..63]` dB-Hz).
     * @param min_cno Minimum required `C/N0` threshold in dB-Hz.
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_min_cno(data::decibel_hertz min_cno) noexcept;

    /**
     * @brief Stages the minimum satellite count required for navigation (`CFG-NAVSPG-INFIL_MINSVS`, `[0..64]`).
     * @param min_svs Minimum number of satellites.
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_min_svs(uint8_t min_svs) noexcept;

    /**
     * @brief Stages the maximum satellite count used in navigation (`CFG-NAVSPG-INFIL_MAXSVS`, `[1..64]`).
     * @param max_svs Maximum number of satellites.
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_max_svs(uint8_t max_svs) noexcept;

    /**
     * @brief Stages both minimum and maximum satellite count limits (`min_svs <= max_svs`).
     * @param min_svs Minimum number of satellites (`[0..64]`).
     * @param max_svs Maximum number of satellites (`[1..64]`).
     * @return `ok`, `invalid_argument` if `min_svs > max_svs`, `out_of_range`, or `full`.
     */
    castle::status set_sv_limits(uint8_t min_svs, uint8_t max_svs) noexcept;

    /**
     * @brief Stages the GNSS measurement epoch interval (`CFG-RATE-MEAS`, `[25..65535]` ms).
     * @param period Time between GNSS measurements in milliseconds.
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_meas_period(gnss::milliseconds period) noexcept;

    /**
     * @brief Stages the ratio of measurements per navigation solution (`CFG-RATE-NAV`, `[1..127]`).
     * @param cycles Number of measurement epochs per navigation solution.
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_nav_cycles(uint16_t cycles) noexcept;

    /**
     * @brief Stages both `CFG-RATE-MEAS` (`meas_period`) and `CFG-RATE-NAV` (`nav_cycles`).
     * @param meas_period Measurement interval (`[25..65535]` ms).
     * @param nav_cycles Measurements per navigation solution (`[1..127]`, default `1`).
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_navigation_rate(gnss::milliseconds meas_period, uint16_t nav_cycles = 1U) noexcept;

    /**
     * @brief Stages the high-priority navigation output rate (`CFG-RATE-NAV_PRIO`, `[0..30]` Hz).
     * @param rate Priority navigation solution rate in Hz (`0` disables priority output).
     * @return `ok`, `out_of_range`, or `full`.
     */
    castle::status set_priority_nav_rate(data::hertz_u8 rate) noexcept;

    /**
     * @brief Stages the periodic output decimation rate of `msg` on receiver `port` (`CFG-MSGOUT-UBX-*`).
     * @param msg Target periodic UBX message identifier.
     * @param port Host/receiver UART port index (`0` = UART1, `1` = UART2).
     * @param rate Output rate in navigation epochs per message (`0` = disabled, `1` = every epoch).
     * @return `ok`, `invalid_argument`, or `full`.
     */
    castle::status set_message_rate(ubx_output_msg msg, port_index port, uint8_t rate) noexcept;

    /**
     * @brief Stages the master sensor-fusion / dead-reckoning switch (`CFG-SFCORE-USE_SF`).
     * @param enable `true` to enable ADR/UDR sensor fusion, `false` for GNSS-only navigation.
     * @return `ok` or `full`.
     */
    castle::status set_sensor_fusion(bool enable) noexcept;

    /**
     * @brief Stages all engaged optional fields from `options` (`CFG-SFCORE`, `CFG-SFIMU`, `CFG-SFODO`).
     * @param options Composite sensor-fusion settings; unengaged fields are skipped.
     * @return `ok` or `full`.
     */
    castle::status set_sensor_fusion_options(const sensor_fusion_options& options) noexcept;

private:
    /** @brief Deduplicated `(key_id, config_value)` staging vector. */
    castle::dsa::vector<entry, max_batch_entries> entries_{};
    /** @brief Target `UBX-CFG-VALSET` storage layer bitmask (`RAM=0x01`, `BBR=0x02`, `FLASH=0x04`). */
    uint8_t layers_ = castle::protocols::ubx::messages::cfg_valset<>::LAYERS_RAM;
};

/**
 * @brief Dense slot index identifying each built-in UBX configuration callback target.
 *
 * Enumerator order MUST match `k_default_bindings` in `remote_config.cpp` 1-to-1
 * (enforced at compile time via `static_assert`).
 */
enum class target_id : uint8_t
{
    layers = 0U,              /**< Target `CFG-VALSET` storage layer (`"ram"`, `"bbr"`, `"flash"`, `"all"`, or `1..7`). */

    gps_enable,               /**< `CFG-SIGNAL-GPS_ENA` (`0x1031001F`). */
    sbas_enable,              /**< `CFG-SIGNAL-SBAS_ENA` (`0x10310020`). */
    galileo_enable,           /**< `CFG-SIGNAL-GAL_ENA` (`0x10310021`). */
    beidou_enable,            /**< `CFG-SIGNAL-BDS_ENA` (`0x10310022`). */
    qzss_enable,              /**< `CFG-SIGNAL-QZSS_ENA` (`0x10310024`). */
    glonass_enable,           /**< `CFG-SIGNAL-GLO_ENA` (`0x10310025`). */
    navic_enable,             /**< `CFG-SIGNAL-NAVIC_ENA` (`0x10310026`). */

    gps_l1ca,                 /**< `CFG-SIGNAL-GPS_L1CA_ENA` (`0x10310001`). */
    gps_l2c,                  /**< `CFG-SIGNAL-GPS_L2C_ENA` (`0x10310003`). */
    gps_l5,                   /**< `CFG-SIGNAL-GPS_L5_ENA` (`0x10310004`). */
    sbas_l1ca,                /**< `CFG-SIGNAL-SBAS_L1CA_ENA` (`0x10310005`). */
    gal_e1,                   /**< `CFG-SIGNAL-GAL_E1_ENA` (`0x10310007`). */
    gal_e5a,                  /**< `CFG-SIGNAL-GAL_E5A_ENA` (`0x10310009`). */
    gal_e5b,                  /**< `CFG-SIGNAL-GAL_E5B_ENA` (`0x1031000A`). */
    bds_b1,                   /**< `CFG-SIGNAL-BDS_B1_ENA` (`0x1031000D`). */
    bds_b1c,                  /**< `CFG-SIGNAL-BDS_B1C_ENA` (`0x1031000F`). */
    bds_b2,                   /**< `CFG-SIGNAL-BDS_B2_ENA` (`0x1031000E`). */
    bds_b5,                   /**< `CFG-SIGNAL-BDS_B2A_ENA` (`0x10310028`). */
    qzss_l1ca,                /**< `CFG-SIGNAL-QZSS_L1CA_ENA` (`0x10310012`). */
    qzss_l1s,                 /**< `CFG-SIGNAL-QZSS_L1S_ENA` (`0x10310014`). */
    qzss_l2c,                 /**< `CFG-SIGNAL-QZSS_L2C_ENA` (`0x10310015`). */
    qzss_l5,                  /**< `CFG-SIGNAL-QZSS_L5_ENA` (`0x10310017`). */
    glo_l1,                   /**< `CFG-SIGNAL-GLO_L1_ENA` (`0x10310018`). */
    glo_l2,                   /**< `CFG-SIGNAL-GLO_L2_ENA` (`0x1031001A`). */
    navic_l5,                 /**< `CFG-SIGNAL-NAVIC_L5_ENA` (`0x1031001D`). */

    min_elevation_deg,        /**< `CFG-NAVSPG-INFIL_MINELEV` (`0x201100A4`, deg). */
    max_elevation_deg,        /**< Upper elevation check (no hardware UBX key; `90` deg no-op). */
    min_cno_dbhz,             /**< `CFG-NAVSPG-INFIL_MINCNO` (`0x201100A3`, dB-Hz). */
    min_svs,                  /**< `CFG-NAVSPG-INFIL_MINSVS` (`0x201100A1`). */
    max_svs,                  /**< `CFG-NAVSPG-INFIL_MAXSVS` (`0x201100A2`). */

    meas_rate_ms,             /**< `CFG-RATE-MEAS` (`0x30210001`, ms). */
    nav_rate_cycles,          /**< `CFG-RATE-NAV` (`0x30210002`, cycles). */
    prio_rate_hz,             /**< `CFG-RATE-NAV_PRIO` (`0x20210004`, Hz). */
    msgout_nav_pvt_uart1,     /**< `CFG-MSGOUT-UBX_NAV_PVT_UART1` (`0x20910007`). */
    msgout_nav_pvt_uart2,     /**< `CFG-MSGOUT-UBX_NAV_PVT_UART2` (`0x20910008`). */
    msgout_nav_sat_uart1,     /**< `CFG-MSGOUT-UBX_NAV_SAT_UART1` (`0x20910016`). */
    msgout_nav_sat_uart2,     /**< `CFG-MSGOUT-UBX_NAV_SAT_UART2` (`0x20910017`). */
    msgout_nav_dop_uart1,     /**< `CFG-MSGOUT-UBX_NAV_DOP_UART1` (`0x20910039`). */
    msgout_nav_dop_uart2,     /**< `CFG-MSGOUT-UBX_NAV_DOP_UART2` (`0x2091003A`). */
    msgout_nav_sig_uart1,     /**< `CFG-MSGOUT-UBX_NAV_SIG_UART1` (`0x20910346`). */
    msgout_nav_sig_uart2,     /**< `CFG-MSGOUT-UBX_NAV_SIG_UART2` (`0x20910347`). */
    msgout_nav_att_uart1,     /**< `CFG-MSGOUT-UBX_NAV_ATT_UART1` (`0x20910020`). */
    msgout_nav_att_uart2,     /**< `CFG-MSGOUT-UBX_NAV_ATT_UART2` (`0x20910021`). */
    msgout_esf_ins_uart1,     /**< `CFG-MSGOUT-UBX_ESF_INS_UART1` (`0x20910115`). */
    msgout_esf_ins_uart2,     /**< `CFG-MSGOUT-UBX_ESF_INS_UART2` (`0x20910116`). */
    msgout_esf_status_uart1,  /**< `CFG-MSGOUT-UBX_ESF_STATUS_UART1` (`0x20910106`). */
    msgout_esf_status_uart2,  /**< `CFG-MSGOUT-UBX_ESF_STATUS_UART2` (`0x20910107`). */

    sensor_fusion,            /**< `CFG-SFCORE-USE_SF` (`0x10080001`). */
    sf_imu_enable,            /**< `CFG-SFIMU-IMU_EN` (`0x1006001D`). */
    sf_imu_auto_align,        /**< `CFG-SFIMU-AUTO_MNTALG_ENA` (`0x10060027`). */
    sf_use_speed,             /**< `CFG-SFODO-USE_SPEED` (`0x10070003`). */
    sf_wheel_tick_pin,        /**< `CFG-SFODO-USE_WT_PIN` (`0x1007000F`). */
    sf_combine_ticks,         /**< `CFG-SFODO-COMBINE_TICKS` (`0x10070001`). */

    count                     /**< Sentinel slot count (not a valid target). */
};

/** @brief Total number of built-in UBX configuration callback slots. */
static constexpr castle::size_type binding_count = static_cast<castle::size_type>(target_id::count);

/**
 * @brief Strongly-typed descriptor of a built-in default configuration key pre-bound to its UBX callback.
 *
 * Prevents accidental argument swaps in `bind_key("custom_key", keys::gps_enable)` at compile time
 * while providing $O(1)$ slot indexing and the default key string (`name`).
 */
struct default_key
{
    target_id id;     /**< Built-in callback table index. */
    const char* name; /**< Default JSON/XML key spelling when no custom override is bound. */

    /** @brief Returns the null-terminated default key name in `.rodata`. */
    constexpr const char* c_str() const noexcept { return name; }
    /** @brief Returns a `string_view` over the default key name. */
    castle::dsa::string_view view() const noexcept { return castle::dsa::string_view(name); }
};

/**
 * @brief One `(external_key -> default_key)` mapping entry passed to `bind_keys()`.
 */
struct key_binding
{
    const char* external_key = nullptr;              /**< Null-terminated custom key or multi-layer path (e.g. `"configs.services.gnss.gps@enabled"`). */
    default_key target{target_id::layers, "layers"}; /**< Built-in default key target (e.g. `keys::gps_enable`). */
};
} // namespace remote_config_types

/**
 * @brief Built-in default keys pre-attached to fixed UBX configuration callbacks.
 *
 * Use these constants as the target of `remote_config::bind_key(custom_key, keys::<target>)`
 * (or directly in JSON/XML payloads when using the default key names).
 */
namespace keys
{
using remote_config_types::default_key;
using remote_config_types::target_id;

/** @brief Target `UBX-CFG-VALSET` storage layer mask (`"ram"`, `"bbr"`, `"flash"`, `"all"`, or `1..7`). */
static constexpr default_key layers{target_id::layers, "layers"};

/** @name Constellation Enable Keys (`CFG-SIGNAL-*_ENA`) @{ */
static constexpr default_key gps_enable{target_id::gps_enable, "gps_enable"};
static constexpr default_key sbas_enable{target_id::sbas_enable, "sbas_enable"};
static constexpr default_key galileo_enable{target_id::galileo_enable, "galileo_enable"};
static constexpr default_key beidou_enable{target_id::beidou_enable, "beidou_enable"};
static constexpr default_key qzss_enable{target_id::qzss_enable, "qzss_enable"};
static constexpr default_key glonass_enable{target_id::glonass_enable, "glonass_enable"};
static constexpr default_key navic_enable{target_id::navic_enable, "navic_enable"};
/** @} */

/** @name Individual RF Signal Band Enable Keys (`CFG-SIGNAL-*_*_ENA`) @{ */
static constexpr default_key gps_l1ca{target_id::gps_l1ca, "gps_l1ca"};
static constexpr default_key gps_l2c{target_id::gps_l2c, "gps_l2c"};
static constexpr default_key gps_l5{target_id::gps_l5, "gps_l5"};
static constexpr default_key sbas_l1ca{target_id::sbas_l1ca, "sbas_l1ca"};
static constexpr default_key gal_e1{target_id::gal_e1, "gal_e1"};
static constexpr default_key gal_e5a{target_id::gal_e5a, "gal_e5a"};
static constexpr default_key gal_e5b{target_id::gal_e5b, "gal_e5b"};
static constexpr default_key bds_b1{target_id::bds_b1, "bds_b1"};
static constexpr default_key bds_b1c{target_id::bds_b1c, "bds_b1c"};
static constexpr default_key bds_b2{target_id::bds_b2, "bds_b2"};
static constexpr default_key bds_b5{target_id::bds_b5, "bds_b5"};
/** @brief Alias of `bds_b5` targeting `CFG-SIGNAL-BDS_B2A_ENA` (`0x10310028`). */
static constexpr default_key bds_b2a = bds_b5;
static constexpr default_key qzss_l1ca{target_id::qzss_l1ca, "qzss_l1ca"};
static constexpr default_key qzss_l1s{target_id::qzss_l1s, "qzss_l1s"};
static constexpr default_key qzss_l2c{target_id::qzss_l2c, "qzss_l2c"};
static constexpr default_key qzss_l5{target_id::qzss_l5, "qzss_l5"};
static constexpr default_key glo_l1{target_id::glo_l1, "glo_l1"};
static constexpr default_key glo_l2{target_id::glo_l2, "glo_l2"};
static constexpr default_key navic_l5{target_id::navic_l5, "navic_l5"};
/** @} */

/** @name Navigation Input Filter Keys (`CFG-NAVSPG-INFIL_*`) @{ */
static constexpr default_key min_elevation_deg{target_id::min_elevation_deg, "min_elevation_deg"};
static constexpr default_key max_elevation_deg{target_id::max_elevation_deg, "max_elevation_deg"};
static constexpr default_key min_cno_dbhz{target_id::min_cno_dbhz, "min_cno_dbhz"};
static constexpr default_key min_svs{target_id::min_svs, "min_svs"};
static constexpr default_key max_svs{target_id::max_svs, "max_svs"};
/** @} */

/** @name Solution Rate and UART Message Output Keys (`CFG-RATE-*`, `CFG-MSGOUT-*`) @{ */
static constexpr default_key meas_rate_ms{target_id::meas_rate_ms, "meas_rate_ms"};
static constexpr default_key nav_rate_cycles{target_id::nav_rate_cycles, "nav_rate_cycles"};
static constexpr default_key prio_rate_hz{target_id::prio_rate_hz, "prio_rate_hz"};
static constexpr default_key msgout_nav_pvt_uart1{target_id::msgout_nav_pvt_uart1, "msgout_nav_pvt_uart1"};
static constexpr default_key msgout_nav_pvt_uart2{target_id::msgout_nav_pvt_uart2, "msgout_nav_pvt_uart2"};
static constexpr default_key msgout_nav_sat_uart1{target_id::msgout_nav_sat_uart1, "msgout_nav_sat_uart1"};
static constexpr default_key msgout_nav_sat_uart2{target_id::msgout_nav_sat_uart2, "msgout_nav_sat_uart2"};
static constexpr default_key msgout_nav_dop_uart1{target_id::msgout_nav_dop_uart1, "msgout_nav_dop_uart1"};
static constexpr default_key msgout_nav_dop_uart2{target_id::msgout_nav_dop_uart2, "msgout_nav_dop_uart2"};
static constexpr default_key msgout_nav_sig_uart1{target_id::msgout_nav_sig_uart1, "msgout_nav_sig_uart1"};
static constexpr default_key msgout_nav_sig_uart2{target_id::msgout_nav_sig_uart2, "msgout_nav_sig_uart2"};
static constexpr default_key msgout_nav_att_uart1{target_id::msgout_nav_att_uart1, "msgout_nav_att_uart1"};
static constexpr default_key msgout_nav_att_uart2{target_id::msgout_nav_att_uart2, "msgout_nav_att_uart2"};
static constexpr default_key msgout_esf_ins_uart1{target_id::msgout_esf_ins_uart1, "msgout_esf_ins_uart1"};
static constexpr default_key msgout_esf_ins_uart2{target_id::msgout_esf_ins_uart2, "msgout_esf_ins_uart2"};
static constexpr default_key msgout_esf_status_uart1{target_id::msgout_esf_status_uart1, "msgout_esf_status_uart1"};
static constexpr default_key msgout_esf_status_uart2{target_id::msgout_esf_status_uart2, "msgout_esf_status_uart2"};
/** @} */

/** @name Sensor-Fusion / Dead-Reckoning Keys (`CFG-SFCORE-*`, `CFG-SFIMU-*`, `CFG-SFODO-*`) @{ */
static constexpr default_key sensor_fusion{target_id::sensor_fusion, "sensor_fusion"};
static constexpr default_key sf_imu_enable{target_id::sf_imu_enable, "sf_imu_enable"};
static constexpr default_key sf_imu_auto_align{target_id::sf_imu_auto_align, "sf_imu_auto_align"};
static constexpr default_key sf_use_speed{target_id::sf_use_speed, "sf_use_speed"};
static constexpr default_key sf_wheel_tick_pin{target_id::sf_wheel_tick_pin, "sf_wheel_tick_pin"};
static constexpr default_key sf_combine_ticks{target_id::sf_combine_ticks, "sf_combine_ticks"};
/** @} */
} // namespace keys

/**
 * @brief Service-layer feature providing typed UBX configuration controls and custom-bindable
 *        asynchronous JSON/XML remote configuration ingestion.
 *
 * Runs all JSON/XML parsing and DOM traversal on its dedicated `remote_cfg` worker thread using
 * `.bss`-resident workspaces, then commits staged changes in one atomic `UBX-CFG-VALSET` request
 * through `hal::gnss_hal::send_valset()`.
 */
class remote_config final
    : public feature<remote_config,
                     8U,
                     static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_STACK_SIZE)>
{
    friend class feature<remote_config,
                         8U,
                         static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_STACK_SIZE)>;

public:
    /** @brief Re-exported inbound payload format selector (`auto_detect`, `json`, `xml`). */
    using payload_format = remote_config_types::payload_format;
    /** @brief Re-exported GNSS constellation enumeration. */
    using constellation = remote_config_types::constellation;
    /** @brief Re-exported RF signal band enumeration. */
    using signal_band = remote_config_types::signal_band;
    /** @brief Re-exported `(constellation, enable)` pair for batch constellation updates. */
    using constellation_toggle = remote_config_types::constellation_toggle;
    /** @brief Re-exported `(signal_band, enable)` pair for batch signal updates. */
    using signal_toggle = remote_config_types::signal_toggle;
    /** @brief Re-exported periodic UBX output message enumeration. */
    using ubx_output_msg = remote_config_types::ubx_output_msg;
    /** @brief Re-exported composite sensor-fusion configuration struct. */
    using sensor_fusion_options = remote_config_types::sensor_fusion_options;
    /** @brief Re-exported format-agnostic scalar value view. */
    using scalar_value = remote_config_types::scalar_value;
    /** @brief Re-exported `CFG-VALSET` staging builder. */
    using config_batch = remote_config_types::config_batch;
    /** @brief Re-exported built-in callback slot identifier. */
    using target_id = remote_config_types::target_id;
    /** @brief Re-exported strongly-typed built-in key descriptor. */
    using default_key = remote_config_types::default_key;
    /** @brief Re-exported `(external_key -> default_key)` binding entry. */
    using key_binding = remote_config_types::key_binding;
    /** @brief Fixed-capacity owning string storing one canonical key or multi-layer path. */
    using key_name_string = castle::dsa::string<remote_config_types::max_key_name_length>;
    /** @brief Asynchronous completion callback invoked with `ACK`/`NAK`/error `castle::status`. */
    using completion_callback = hal::ubx_controller::valset_callback;

    /** @brief Maximum UBX key/value items staged per `config_batch`. */
    static constexpr castle::size_type max_batch_entries = remote_config_types::max_batch_entries;
    /** @brief Maximum byte length accepted per JSON/XML configuration payload. */
    static constexpr castle::size_type max_payload_bytes = remote_config_types::max_payload_bytes;
    /** @brief Maximum pending JSON/XML payloads buffered in `queue_slots_`. */
    static constexpr castle::size_type queue_depth = remote_config_types::queue_depth;
    /** @brief Total number of built-in `keys::*` callback slots. */
    static constexpr castle::size_type binding_count = remote_config_types::binding_count;
    /** @brief Maximum byte length of a canonical bound key or multi-layer path. */
    static constexpr castle::size_type max_key_name_length = remote_config_types::max_key_name_length;

    /**
     * @brief Constructs the `remote_config` feature node within `location_service`'s object graph.
     *
     * @param config Static/boot configuration (`enabled`, default `valset_layers`, `reject_unknown_keys`).
     * @param store Shared service data store (used only to record `remote_config_apply` API requests).
     * @param hal Hardware adaptation layer used to transmit `UBX-CFG-VALSET` frames.
     */
    remote_config(const config::remote_config_config& config,
                  data::store& store,
                  hal::gnss_hal& hal) noexcept;

    /**
     * @brief Activates the `remote_cfg` worker thread with zero store subscriptions
     *        (or stops its worker thread when `config_.enabled` is `false`).
     *
     * @return `ok` on success, or the underlying `feature::attach()` failure status.
     */
    castle::status init() noexcept;

    /** @brief Returns whether `remote_config` is enabled in `remote_config_config`. */
    bool enabled() const noexcept;

    // -------------------------------------------------------------------------
    // Runtime Custom JSON/XML Key -> Built-In Default Key Binding API
    // -------------------------------------------------------------------------

    /**
     * @brief Binds a custom JSON/XML key or multi-layer path to a built-in `default_key`
     *        (e.g. `keys::gps_enable`) and its pre-attached UBX callback (thread-safe).
     *
     * Supported path syntax (canonicalized on bind):
     * - Dot or slash hierarchy: `"configs.services.gnss.min_cno"` or `"configs/services/gnss/min_cno"`
     * - Explicit XML/JSON attribute leaf: `"configs.services.gnss.gps@enabled"` or `"@storage_layer"`
     *   (plain dot leaves such as `"configs.services.gnss.gps.enabled"` or `"storage_layer"` also match
     *   XML attributes when no child element of that name exists)
     * - 0-based array / N-th XML sibling index: `"profiles[0].services.gnss.min_cno"`
     *
     * @param external_key Non-empty key or multi-layer path (`<= max_key_name_length` bytes canonical).
     * @param target Built-in default key constant from `gnss::service::keys`.
     * @return `ok` on success, `invalid_argument` if malformed/too long, or `already_exists` if
     *         another target already resolves to the same canonical path.
     */
    castle::status bind_key(castle::dsa::string_view external_key, default_key target) noexcept;

    /**
     * @brief Binds a custom JSON/XML key or path to a built-in default key looked up by string name
     *        (useful when loading key mappings from external configuration tables; thread-safe).
     *
     * @param external_key Non-empty custom key or multi-layer path (e.g. `"configs.gnss.gps_sat"`).
     * @param default_key_name Built-in default key name (e.g. `"gps_enable"`).
     * @return `ok`, `not_found` if `default_key_name` is unknown, `invalid_argument`, or `already_exists`.
     */
    castle::status bind_key_by_name(castle::dsa::string_view external_key,
                                    castle::dsa::string_view default_key_name) noexcept;

    /**
     * @brief Atomically binds multiple `(external_key, default_key)` pairs (all-or-nothing; thread-safe).
     *
     * Validates every entry and checks the complete post-commit binding table for path collisions
     * before mutating state, allowing atomic key swaps across targets in one call.
     *
     * @param bindings Non-empty view of `(external_key, target)` entries.
     * @return `ok` on success, `invalid_argument` if empty/malformed, or `already_exists` on collision.
     */
    castle::status bind_keys(castle::dsa::array_view<const key_binding> bindings) noexcept;

    /**
     * @brief Convenience fixed-array overload of `bind_keys()`.
     *
     * @tparam Count Number of elements in `bindings`.
     * @param bindings C-style array of `(external_key, target)` entries.
     * @return `ok` on success, `invalid_argument`, or `already_exists`.
     */
    template <castle::size_type Count>
    castle::status bind_keys(const key_binding (&bindings)[Count]) noexcept
    {
        return bind_keys(castle::dsa::array_view<const key_binding>(bindings, Count));
    }

    /**
     * @brief Restores `target` back to its built-in default key string (thread-safe).
     *
     * @param target Built-in default key slot to restore.
     * @return `ok` on success, `invalid_argument` if `target` is out of range, or `already_exists`
     *         if another target is currently bound to a path colliding with `target.name`.
     */
    castle::status unbind_key(default_key target) noexcept;

    /** @brief Restores every built-in target back to its default `keys::*` string (thread-safe). */
    void reset_key_bindings() noexcept;

    /**
     * @brief Returns the canonical JSON/XML key or multi-layer path currently bound to `target` (thread-safe).
     *
     * @param target Built-in default key slot to query.
     * @return Active canonical key string (or empty string if `target` is invalid).
     */
    key_name_string bound_key(default_key target) const noexcept;

    // -------------------------------------------------------------------------
    // Asynchronous JSON/XML Ingestion API
    // -------------------------------------------------------------------------

    /**
     * @brief Enqueues a JSON or XML configuration string for asynchronous parsing on `remote_cfg`
     *        and atomic `UBX-CFG-VALSET` dispatch (non-blocking, thread-safe).
     *
     * If the document parses cleanly and matches zero bound keys, `on_complete(status::ok)` is
     * invoked without transmitting an empty `CFG-VALSET` frame.
     *
     * @param payload UTF-8 JSON object or XML document text (`1..max_payload_bytes` bytes).
     * @param format Explicit parser selection or `payload_format::auto_detect`.
     * @param on_complete Optional callback invoked once parsing fails or `UBX-ACK-ACK`/`NAK` settles.
     * @return `ok` if queued, `unsupported` if disabled, `invalid_state` if inactive,
     *         `invalid_argument` if empty, `out_of_range` if oversized, or `full` if queue is full.
     */
    castle::status submit_config(castle::dsa::string_view payload,
                                 payload_format format = payload_format::auto_detect,
                                 completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Submits a JSON or XML configuration string and blocks up to `timeout` for both async
     *        parsing on `remote_cfg` and receiver `UBX-ACK-ACK` / `UBX-ACK-NAK` (thread-safe).
     *
     * @warning Must NOT be called from the `remote_cfg` or `gnss_ctrl` worker threads (would self-deadlock).
     *
     * @param payload UTF-8 JSON object or XML document text (`1..max_payload_bytes` bytes).
     * @param format Explicit parser selection or `payload_format::auto_detect`.
     * @param timeout Maximum wait duration for parse + receiver acknowledgment.
     * @return `ok` on `UBX-ACK-ACK` (or valid no-op payload), `interrupted` if suspended/stopped,
     *         `time_out` if deadline expires, or parse/dispatch/NAK error status.
     */
    castle::status submit_config_sync(castle::dsa::string_view payload,
                                      payload_format format = payload_format::auto_detect,
                                      gnss::milliseconds timeout = gnss::milliseconds(2500)) noexcept;

    // -------------------------------------------------------------------------
    // Direct Typed C++ Control API
    // -------------------------------------------------------------------------

    /**
     * @brief Dispatches a pre-built `config_batch` via `gnss_hal::send_valset()` (thread-safe).
     *
     * @param batch Non-empty staged `CFG-VALSET` batch.
     * @param on_complete Optional completion callback invoked on `UBX-ACK-ACK` / `NAK` / timeout.
     * @return `ok` if queued in `ubx_controller`, `unsupported` if disabled, `invalid_state` if
     *         not active, `invalid_argument` if `batch.empty()`, or HAL queue error.
     */
    castle::status apply_batch(const config_batch& batch,
                               completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Enables or disables a single GNSS constellation (`CFG-SIGNAL-*_ENA`).
     *
     * @param system Constellation to configure.
     * @param enable `true` to enable tracking, `false` to disable.
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, or validation/dispatch error status.
     */
    castle::status set_constellation(constellation system,
                                     bool enable,
                                     completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Enables or disables multiple GNSS constellations in one atomic `CFG-VALSET` transaction.
     *
     * @param toggles Non-empty view of `(constellation, enable)` items.
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `invalid_argument` if `toggles` is empty, or dispatch error status.
     */
    castle::status set_constellations(castle::dsa::array_view<const constellation_toggle> toggles,
                                      completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Enables or disables a single RF signal band (`CFG-SIGNAL-*_*_ENA`).
     *
     * @param band RF signal band to configure.
     * @param enable `true` to enable signal processing, `false` to disable.
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, or validation/dispatch error status.
     */
    castle::status set_signal(signal_band band,
                              bool enable,
                              completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Enables or disables multiple RF signal bands in one atomic `CFG-VALSET` transaction.
     *
     * @param toggles Non-empty view of `(signal_band, enable)` items.
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `invalid_argument` if `toggles` is empty, or dispatch error status.
     */
    castle::status set_signals(castle::dsa::array_view<const signal_toggle> toggles,
                               completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures the minimum satellite elevation mask (`CFG-NAVSPG-INFIL_MINELEV`).
     *
     * @param min_elev Minimum satellite elevation angle (`[-90..90]` degrees).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `out_of_range`, or dispatch error status.
     */
    castle::status set_min_elevation(data::elevation_degrees min_elev,
                                     completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Validates a maximum satellite elevation cap (`90` deg no-op; `< 90` deg `unsupported`).
     *
     * @param max_elev Requested maximum elevation angle (`[-90..90]` degrees).
     * @param on_complete Optional callback invoked immediately on `max_elev == 90`.
     * @return `ok` when `max_elev == 90`, `unsupported` when `< 90` or disabled, `out_of_range`, or `invalid_state`.
     */
    castle::status set_max_elevation(data::elevation_degrees max_elev,
                                     completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures the minimum satellite carrier-to-noise threshold (`CFG-NAVSPG-INFIL_MINCNO`).
     *
     * @param min_cno Minimum `C/N0` threshold (`[0..63]` dB-Hz).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `out_of_range`, or dispatch error status.
     */
    castle::status set_min_cno(data::decibel_hertz min_cno,
                               completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures both minimum and maximum satellites used in navigation (`MINSVS` / `MAXSVS`).
     *
     * @param min_svs Minimum satellite count (`[0..64]`, `<= max_svs`).
     * @param max_svs Maximum satellite count (`[1..64]`, `>= min_svs`).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `invalid_argument` if `min_svs > max_svs`, `out_of_range`, or dispatch error.
     */
    castle::status set_sv_limits(uint8_t min_svs,
                                 uint8_t max_svs,
                                 completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures receiver measurement period (`CFG-RATE-MEAS`) and navigation cycle ratio (`CFG-RATE-NAV`).
     *
     * @param meas_period Time between GNSS measurements (`[25..65535]` ms).
     * @param nav_cycles Measurements per navigation solution (`[1..127]`, default `1`).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `out_of_range`, or dispatch error status.
     */
    castle::status set_navigation_rate(gnss::milliseconds meas_period,
                                       uint16_t nav_cycles = 1U,
                                       completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures high-priority navigation solution output rate (`CFG-RATE-NAV_PRIO`, ADR/UDR).
     *
     * @param rate Output rate (`[0..30]` Hz; `0` disables priority navigation rate).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `out_of_range`, or dispatch error status.
     */
    castle::status set_priority_nav_rate(data::hertz_u8 rate,
                                         completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures periodic output rate of `msg` on receiver UART `port` (`CFG-MSGOUT-UBX-*`).
     *
     * @param msg Periodic UBX message to configure.
     * @param port Receiver UART port index (`0` = UART1, `1` = UART2).
     * @param rate Solution-epoch decimation (`0` = off, `1` = every epoch, `N` = every Nth epoch).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `invalid_argument`, or dispatch error status.
     */
    castle::status set_message_rate(ubx_output_msg msg,
                                    port_index port,
                                    uint8_t rate,
                                    completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Enables or disables receiver sensor fusion / dead reckoning (`CFG-SFCORE-USE_SF`).
     *
     * @param enable `true` to enable sensor fusion, `false` to disable.
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, or dispatch error status.
     */
    castle::status set_sensor_fusion(bool enable,
                                     completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Configures multiple sensor-fusion parameters (`SFCORE`, `SFIMU`, `SFODO`) atomically.
     *
     * @param options Composite sensor-fusion options (at least one `optional` field must be engaged).
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `invalid_argument` if no option is engaged, or dispatch error status.
     */
    castle::status set_sensor_fusion_options(const sensor_fusion_options& options,
                                             completion_callback on_complete = nullptr) noexcept;

    /**
     * @brief Dispatches any arbitrary u-blox configuration key by symbolic name or numeric ID string.
     *
     * @param key_name Symbolic u-blox key (e.g. `"CFG-UART1-BAUDRATE"`) or numeric key ID string.
     * @param value Width-compatible configuration value.
     * @param on_complete Optional `CFG-VALSET` completion callback.
     * @return `ok` if queued, `not_found` if `key_name` is unrecognized, or dispatch error status.
     */
    castle::status set_ubx_key(castle::dsa::string_view key_name,
                               hal::ubx_controller::config_value value,
                               completion_callback on_complete = nullptr) noexcept;

    /** @brief Returns total JSON/XML payloads parsed and accepted since startup (lock-free). */
    uint32_t payloads_accepted() const noexcept;
    /** @brief Returns total JSON/XML payloads rejected due to parse, validation, or HAL errors (lock-free). */
    uint32_t payloads_rejected() const noexcept;
    /** @brief Returns cumulative count of UBX keys dispatched via `CFG-VALSET` since startup (lock-free). */
    uint32_t keys_dispatched() const noexcept;

private:
    /** @brief Maximum DOM nodes allocated in `.bss` for `json_doc_` and `xml_doc_`. */
    static constexpr castle::size_type max_dom_nodes = static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_MAX_NODES);
    /** @brief Maximum XML attributes allocated in `.bss` for `xml_doc_`. */
    static constexpr castle::size_type max_xml_attributes = static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_MAX_ATTRIBUTES);
    /** @brief Maximum container nesting depth accepted by `json_doc_` and `xml_doc_`. */
    static constexpr castle::size_type max_dom_depth = static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_MAX_DEPTH);

    /** @brief Fixed-capacity `.bss` JSON DOM workspace type. */
    using json_document_type = castle::serialization::json::document<max_dom_nodes, max_payload_bytes, max_dom_depth>;
    /** @brief Fixed-capacity `.bss` XML DOM workspace type. */
    using xml_document_type = castle::serialization::xml::document<max_dom_nodes, max_xml_attributes, max_payload_bytes, max_dom_depth>;

    /**
     * @brief One pending inbound configuration payload stored in the bounded ring `queue_slots_`.
     */
    struct queued_payload
    {
        castle::dsa::string<max_payload_bytes> text{}; /**< Owned copy of the JSON/XML payload text. */
        payload_format format = payload_format::auto_detect; /**< Requested or auto-detected parser format. */
        completion_callback on_complete{nullptr}; /**< Caller notification callback. */
    };

    /** @brief Cancels queued payloads with `status::interrupted` when entering `suspended`. */
    void on_suspend() noexcept;
    /** @brief Cancels queued payloads with `status::interrupted` when shutting down. */
    void on_shutdown() noexcept;

    /** @brief Returns the active key view for `slot_idx` (`bound_keys_` override or `.rodata` default; caller holds `binding_lock_`). */
    castle::dsa::string_view active_key_unlocked(castle::size_type slot_idx) const noexcept;
    /** @brief Stores `key` in `bound_keys_[slot_idx]` or clears it when identical to the built-in default (caller holds `binding_lock_`). */
    void assign_slot_key_unlocked(castle::size_type slot_idx, castle::dsa::string_view key) noexcept;

    /** @brief Worker-thread loop popping queued payloads, building `batch_scratch_`, and calling `hal_.send_valset()`. */
    void process_pending() noexcept;
    /** @brief Pops all queued payloads and invokes their completion callbacks with `reason` outside `queue_lock_`. */
    void drain_pending_payloads(castle::status reason) noexcept;
    /** @brief Detects format, snapshots active key bindings, and populates `batch` from `payload`. */
    castle::status parse_and_build(castle::dsa::string_view payload,
                                   payload_format format,
                                   config_batch& batch) noexcept;
    /** @brief Parses `payload` into `json_doc_` and resolves all bound paths in `keys_snapshot` into `batch`. */
    castle::status parse_json_payload(castle::dsa::string_view payload,
                                      const castle::dsa::array<key_name_string, binding_count>& keys_snapshot,
                                      config_batch& batch) noexcept;
    /** @brief Verifies under `reject_unknown_keys` that every JSON leaf/container contributed to a matched binding. */
    castle::status validate_json_strict(json_document_type::node_id node_id,
                                        castle::size_type depth,
                                        bool& has_matched_leaf) const noexcept;
    /** @brief Parses `payload` into `xml_doc_` and resolves all bound paths in `keys_snapshot` into `batch`. */
    castle::status parse_xml_payload(castle::dsa::string_view payload,
                                     const castle::dsa::array<key_name_string, binding_count>& keys_snapshot,
                                     config_batch& batch) noexcept;
    /** @brief Verifies under `reject_unknown_keys` that every XML attribute and leaf element matched an active binding. */
    castle::status validate_xml_strict(xml_document_type::node_id element_id,
                                       castle::size_type depth,
                                       bool is_root) const noexcept;

    const config::remote_config_config& config_; /**< Immutable/boot feature configuration reference. */
    hal::gnss_hal& hal_;                         /**< HAL orchestrator dispatching `UBX-CFG-VALSET`. */

    // Feature-thread workspaces (kept in `.bss` off small RTOS worker stacks).
    json_document_type json_doc_{};              /**< Reusable JSON DOM arena owned by `remote_cfg` thread. */
    xml_document_type xml_doc_{};                /**< Reusable XML DOM arena owned by `remote_cfg` thread. */
    config_batch batch_scratch_{};               /**< Reusable `CFG-VALSET` batch builder for `process_pending()`. */
    castle::dsa::array<key_name_string, binding_count> keys_snapshot_{}; /**< Per-payload atomic copy of active key paths. */
    castle::bitset<max_dom_nodes + 1U> matched_json_nodes_{};   /**< Tracks matched JSON node IDs for deduplication and strict mode. */
    castle::bitset<max_dom_nodes + 1U> matched_xml_nodes_{};    /**< Tracks matched XML element IDs for deduplication and strict mode. */
    castle::bitset<max_xml_attributes + 1U> matched_xml_attrs_{}; /**< Tracks matched XML attribute IDs for deduplication and strict mode. */

    // Cross-thread payload queue & runtime custom key-rebinding table.
    castle::sync::mutex queue_lock_{};                          /**< Guards `queue_slots_`, `queue_head_`, `queue_tail_`, `queue_count_`. */
    castle::dsa::array<queued_payload, queue_depth> queue_slots_{}; /**< Ring buffer of pending JSON/XML payloads. */
    castle::size_type queue_head_ = 0U;                         /**< Read index of oldest queued payload. */
    castle::size_type queue_tail_ = 0U;                         /**< Write index for next incoming payload. */
    castle::size_type queue_count_ = 0U;                        /**< Number of payloads currently in `queue_slots_`. */
    castle::atomic<bool> process_posted_{false};                /**< Coalesces wake-up tasks posted to `remote_cfg`. */

    mutable castle::sync::mutex binding_lock_{};                /**< Guards runtime reads/writes of `bound_keys_`. */
    /** @brief Per-`target_id` custom key overrides (empty string = uses `k_default_bindings[idx].target.name`). */
    castle::dsa::array<key_name_string, binding_count> bound_keys_{};

    castle::atomic<uint32_t> payloads_accepted_{0U};            /**< Count of accepted JSON/XML payloads. */
    castle::atomic<uint32_t> payloads_rejected_{0U};            /**< Count of rejected JSON/XML payloads. */
    castle::atomic<uint32_t> keys_dispatched_{0U};              /**< Cumulative UBX keys sent to `gnss_hal`. */
};

} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_REMOTE_CONFIG_HPP
