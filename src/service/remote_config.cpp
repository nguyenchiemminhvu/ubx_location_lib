/**
 * @file remote_config.cpp
 * @brief Implementation of `service::remote_config` default UBX callbacks, custom path bindings, and async JSON/XML dispatch.
 */
#include "gnss/service/remote_config.hpp"

#include "gnss/common/log.hpp"
#include "gnss/ubx_hal/ubx_config_file.hpp"
#include "castle/utility/string_builder.hpp"
#include "castle_ext/serialization/ini.hpp"

namespace gnss
{
namespace service
{

namespace
{

/** @brief Log subsystem tag for remote configuration diagnostics. */
constexpr const char* tag = "remote-cfg";

namespace ubx = castle::protocols::ubx;
namespace json = castle::serialization::json;
namespace xml = castle::serialization::xml;

using castle::dsa::string_view;
using remote_config_types::binding_count;
using remote_config_types::config_batch;
using remote_config_types::constellation;
using remote_config_types::default_key;
using remote_config_types::payload_format;
using remote_config_types::scalar_value;
using remote_config_types::signal_band;
using remote_config_types::ubx_output_msg;

/** @brief Valid `UBX-CFG-VALSET` storage layer bitmask (`RAM | BBR | FLASH`). */
constexpr uint8_t valid_layers_mask = 0x07U;

/** @name UBX-CFG-SIGNAL Constellation Enable Key IDs (`L` = 1-bit boolean) @{ */
constexpr uint32_t key_signal_gps_ena        = 0x1031001FU;
constexpr uint32_t key_signal_sbas_ena       = 0x10310020U;
constexpr uint32_t key_signal_gal_ena        = 0x10310021U;
constexpr uint32_t key_signal_bds_ena        = 0x10310022U;
constexpr uint32_t key_signal_qzss_ena       = 0x10310024U;
constexpr uint32_t key_signal_glo_ena        = 0x10310025U;
constexpr uint32_t key_signal_navic_ena      = 0x10310026U;
/** @} */

/** @name UBX-CFG-SIGNAL Individual RF Band Enable Key IDs (`L` = 1-bit boolean) @{ */
constexpr uint32_t key_signal_gps_l1ca_ena   = 0x10310001U;
constexpr uint32_t key_signal_gps_l2c_ena    = 0x10310003U;
constexpr uint32_t key_signal_gps_l5_ena     = 0x10310004U;
constexpr uint32_t key_signal_sbas_l1ca_ena  = 0x10310005U;
constexpr uint32_t key_signal_gal_e1_ena     = 0x10310007U;
constexpr uint32_t key_signal_gal_e5a_ena    = 0x10310009U;
constexpr uint32_t key_signal_gal_e5b_ena    = 0x1031000AU;
constexpr uint32_t key_signal_bds_b1_ena     = 0x1031000DU;
constexpr uint32_t key_signal_bds_b2_ena     = 0x1031000EU;
constexpr uint32_t key_signal_bds_b1c_ena    = 0x1031000FU;
constexpr uint32_t key_signal_bds_b2a_ena    = 0x10310028U;
constexpr uint32_t key_signal_qzss_l1ca_ena  = 0x10310012U;
constexpr uint32_t key_signal_qzss_l1s_ena   = 0x10310014U;
constexpr uint32_t key_signal_qzss_l2c_ena   = 0x10310015U;
constexpr uint32_t key_signal_qzss_l5_ena    = 0x10310017U;
constexpr uint32_t key_signal_glo_l1_ena     = 0x10310018U;
constexpr uint32_t key_signal_glo_l2_ena     = 0x1031001AU;
constexpr uint32_t key_signal_navic_l5_ena   = 0x1031001DU;
/** @} */

/** @name UBX-CFG-NAVSPG Input Filter Key IDs (`U1` / `I1`) @{ */
constexpr uint32_t key_navspg_infil_minsvs   = 0x201100A1U;
constexpr uint32_t key_navspg_infil_maxsvs   = 0x201100A2U;
constexpr uint32_t key_navspg_infil_mincno   = 0x201100A3U;
constexpr uint32_t key_navspg_infil_minelev  = 0x201100A4U;
/** @} */

/** @name UBX-CFG-RATE Solution Timing Key IDs (`U2` / `U1`) @{ */
constexpr uint32_t key_rate_meas             = 0x30210001U;
constexpr uint32_t key_rate_nav              = 0x30210002U;
constexpr uint32_t key_rate_nav_prio         = 0x20210004U;
/** @} */

/** @name UBX-CFG-SFCORE / SFIMU / SFODO Sensor-Fusion Key IDs (`L` = 1-bit boolean) @{ */
constexpr uint32_t key_sfcore_use_sf         = 0x10080001U;
constexpr uint32_t key_sfimu_auto_mntalg_ena = 0x10060027U;
constexpr uint32_t key_sfimu_imu_en          = 0x1006001DU;
constexpr uint32_t key_sfodo_combine_ticks   = 0x10070001U;
constexpr uint32_t key_sfodo_use_speed       = 0x10070003U;
constexpr uint32_t key_sfodo_use_wt_pin      = 0x1007000FU;
/** @} */

/**
 * @brief Strips leading and trailing ASCII whitespace (`' '`, `'\t'`, `'\r'`, `'\n'`) without copying.
 * @param text Input character slice.
 * @return Trimmed sub-view aliasing `text`.
 */
string_view trim_ascii(string_view text) noexcept
{
    castle::size_type start = 0U;
    castle::size_type end = text.size();
    while ((start < end)
           && ((text[start] == ' ') || (text[start] == '\t')
               || (text[start] == '\r') || (text[start] == '\n')))
    {
        ++start;
    }
    while ((end > start)
           && ((text[end - 1U] == ' ') || (text[end - 1U] == '\t')
               || (text[end - 1U] == '\r') || (text[end - 1U] == '\n')))
    {
        --end;
    }
    return text.substr(start, end - start);
}

/**
 * @brief Performs ASCII case-insensitive equality comparison between two string views.
 * @param lhs First string view.
 * @param rhs Second string view.
 * @return `true` if `lhs` and `rhs` have equal length and match ignoring `'A'..'Z'` case.
 */
bool equal_ignore_case(string_view lhs, string_view rhs) noexcept
{
    if (lhs.size() != rhs.size())
    {
        return false;
    }
    for (castle::size_type i = 0U; i < lhs.size(); ++i)
    {
        char a = lhs[i];
        char b = rhs[i];
        if ((a >= 'A') && (a <= 'Z'))
        {
            a = static_cast<char>(a - 'A' + 'a');
        }
        if ((b >= 'A') && (b <= 'Z'))
        {
            b = static_cast<char>(b - 'A' + 'a');
        }
        if (a != b)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Maps a `constellation` enum to its u-blox `CFG-SIGNAL-*_ENA` 32-bit key ID.
 * @param system Constellation selector.
 * @param[out] key_id Resolved 32-bit UBX key ID on success.
 * @return `true` if `system` is a known enumerator, `false` otherwise.
 */
bool constellation_key(constellation system, uint32_t& key_id) noexcept
{
    switch (system)
    {
        case constellation::gps:     { key_id = key_signal_gps_ena;   return true; }
        case constellation::sbas:    { key_id = key_signal_sbas_ena;  return true; }
        case constellation::galileo: { key_id = key_signal_gal_ena;   return true; }
        case constellation::beidou:  { key_id = key_signal_bds_ena;   return true; }
        case constellation::qzss:    { key_id = key_signal_qzss_ena;  return true; }
        case constellation::glonass: { key_id = key_signal_glo_ena;   return true; }
        case constellation::navic:   { key_id = key_signal_navic_ena; return true; }
    }
    return false;
}

/**
 * @brief Maps a `signal_band` enum to its u-blox `CFG-SIGNAL-*_*_ENA` 32-bit key ID.
 * @param band RF signal band selector.
 * @param[out] key_id Resolved 32-bit UBX key ID on success.
 * @return `true` if `band` is a known enumerator, `false` otherwise.
 */
bool signal_band_key(signal_band band, uint32_t& key_id) noexcept
{
    switch (band)
    {
        case signal_band::gps_l1ca:  { key_id = key_signal_gps_l1ca_ena;  return true; }
        case signal_band::gps_l2c:   { key_id = key_signal_gps_l2c_ena;   return true; }
        case signal_band::gps_l5:    { key_id = key_signal_gps_l5_ena;    return true; }
        case signal_band::sbas_l1ca: { key_id = key_signal_sbas_l1ca_ena; return true; }
        case signal_band::gal_e1:    { key_id = key_signal_gal_e1_ena;    return true; }
        case signal_band::gal_e5a:   { key_id = key_signal_gal_e5a_ena;   return true; }
        case signal_band::gal_e5b:   { key_id = key_signal_gal_e5b_ena;   return true; }
        case signal_band::bds_b1i:   { key_id = key_signal_bds_b1_ena;    return true; }
        case signal_band::bds_b1c:   { key_id = key_signal_bds_b1c_ena;   return true; }
        case signal_band::bds_b2i:   { key_id = key_signal_bds_b2_ena;    return true; }
        case signal_band::bds_b2a:   { key_id = key_signal_bds_b2a_ena;   return true; }
        case signal_band::qzss_l1ca: { key_id = key_signal_qzss_l1ca_ena; return true; }
        case signal_band::qzss_l1s:  { key_id = key_signal_qzss_l1s_ena;  return true; }
        case signal_band::qzss_l2c:  { key_id = key_signal_qzss_l2c_ena;  return true; }
        case signal_band::qzss_l5:   { key_id = key_signal_qzss_l5_ena;   return true; }
        case signal_band::glo_l1:    { key_id = key_signal_glo_l1_ena;    return true; }
        case signal_band::glo_l2:    { key_id = key_signal_glo_l2_ena;    return true; }
        case signal_band::navic_l5:  { key_id = key_signal_navic_l5_ena;  return true; }
    }
    return false;
}

/**
 * @brief Maps `(msg, port)` to its `CFG-MSGOUT-UBX-*_UART1/2` 32-bit key ID.
 * @param msg Periodic UBX message selector.
 * @param port Host/receiver UART port index (`0` = UART1, `1` = UART2).
 * @param[out] key_id Resolved 32-bit UBX key ID on success.
 * @return `true` if both `msg` and `port` are valid, `false` otherwise.
 */
bool message_rate_key(ubx_output_msg msg, port_index port, uint32_t& key_id) noexcept
{
    if (port >= max_ports)
    {
        return false;
    }
    uint32_t uart1_key = 0U;
    switch (msg)
    {
        case ubx_output_msg::nav_pvt:     { uart1_key = 0x20910007U; break; }
        case ubx_output_msg::nav_sat:     { uart1_key = 0x20910016U; break; }
        case ubx_output_msg::nav_dop:     { uart1_key = 0x20910039U; break; }
        case ubx_output_msg::nav_status:  { uart1_key = 0x2091001BU; break; }
        case ubx_output_msg::nav_sig:     { uart1_key = 0x20910346U; break; }
        case ubx_output_msg::nav_timegps: { uart1_key = 0x20910048U; break; }
        case ubx_output_msg::nav_timeutc: { uart1_key = 0x2091005CU; break; }
        case ubx_output_msg::nav_clock:   { uart1_key = 0x20910066U; break; }
        case ubx_output_msg::nav_att:     { uart1_key = 0x20910020U; break; }
        case ubx_output_msg::nav_odo:     { uart1_key = 0x2091007FU; break; }
        case ubx_output_msg::tim_tp:      { uart1_key = 0x2091017EU; break; }
        case ubx_output_msg::esf_ins:     { uart1_key = 0x20910115U; break; }
        case ubx_output_msg::esf_status:  { uart1_key = 0x20910106U; break; }
        case ubx_output_msg::esf_meas:    { uart1_key = 0x20910278U; break; }
        case ubx_output_msg::esf_raw:     { uart1_key = 0x209102A0U; break; }
        case ubx_output_msg::esf_alg:     { uart1_key = 0x20910110U; break; }
        case ubx_output_msg::rxm_measx:   { uart1_key = 0x20910205U; break; }
        case ubx_output_msg::rxm_rawx:    { uart1_key = 0x209102A5U; break; }
        case ubx_output_msg::rxm_tm:      { uart1_key = 0x20910611U; break; }
        case ubx_output_msg::mon_io:      { uart1_key = 0x209101A6U; break; }
        case ubx_output_msg::mon_txbuf:   { uart1_key = 0x2091019CU; break; }
        case ubx_output_msg::mon_span:    { uart1_key = 0x2091038CU; break; }
        case ubx_output_msg::mon_sys:     { uart1_key = 0x2091069EU; break; }
        case ubx_output_msg::sec_sig:     { uart1_key = 0x20910635U; break; }
    }
    if (uart1_key == 0U)
    {
        return false;
    }
    // In u-blox Gen9/10 CFG-MSGOUT tables, UART2 key IDs always equal `UART1_key_id + 1`.
    key_id = uart1_key + static_cast<uint32_t>(port);
    return true;
}

// -----------------------------------------------------------------------------
// Fixed Built-In UBX Callbacks Pre-Bound to `gnss::service::keys::*`
// -----------------------------------------------------------------------------

/** @brief Signature of all stateless `.rodata` scalar-to-`config_batch` UBX target callbacks. */
using static_key_fn = castle::status (*)(const scalar_value&, config_batch&) noexcept;

/** @brief `.rodata` pairing of a built-in `default_key` descriptor and its UBX staging handler. */
struct default_binding_entry
{
    default_key target;     /**< Built-in default key metadata (`id` + default spelling). */
    static_key_fn callback; /**< Stateless handler converting `scalar_value` into `config_batch` item(s). */
};

/**
 * @brief Built-in callback for `keys::layers`: parses named layer strings (`"ram"`, `"bbr"`,
 *        `"flash"`, `"all"`) or numeric bitmasks (`1..7`) into `batch.set_layers()`.
 */
castle::status cb_layers(const scalar_value& val, config_batch& batch) noexcept
{
    const string_view text = trim_ascii(val.raw_text());
    if (equal_ignore_case(text, string_view("ram")))
    {
        return batch.set_layers(ubx::messages::cfg_valset<>::LAYERS_RAM);
    }
    if (equal_ignore_case(text, string_view("bbr")))
    {
        return batch.set_layers(ubx::messages::cfg_valset<>::LAYERS_BBR);
    }
    if (equal_ignore_case(text, string_view("flash")))
    {
        return batch.set_layers(ubx::messages::cfg_valset<>::LAYERS_FLASH);
    }
    if (equal_ignore_case(text, string_view("all")))
    {
        return batch.set_layers(valid_layers_mask);
    }
    // Fall back to numeric layer bitmask (`1..7`) when not a symbolic layer name.
    uint8_t mask = 0U;
    const castle::status parsed = val.as_int_range<uint8_t>(1U, valid_layers_mask, mask);
    if (parsed != castle::status::ok)
    {
        return parsed;
    }
    return batch.set_layers(mask);
}

/** @brief Template callback staging boolean enable/disable for constellation `System`. */
template <constellation System>
castle::status cb_constellation(const scalar_value& val, config_batch& batch) noexcept
{
    bool flag = false;
    const castle::status status = val.as_bool(flag);
    return (status == castle::status::ok) ? batch.set_constellation(System, flag) : status;
}

/** @brief Template callback staging boolean enable/disable for RF signal `Band`. */
template <signal_band Band>
castle::status cb_signal(const scalar_value& val, config_batch& batch) noexcept
{
    bool flag = false;
    const castle::status status = val.as_bool(flag);
    return (status == castle::status::ok) ? batch.set_signal(Band, flag) : status;
}

/** @brief Callback staging minimum satellite elevation angle (`[-90..90]` deg). */
castle::status cb_min_elevation(const scalar_value& val, config_batch& batch) noexcept
{
    int8_t deg = 0;
    const castle::status status = val.as_int_range<int8_t>(-90, 90, deg);
    return (status == castle::status::ok) ? batch.set_min_elevation(data::elevation_degrees(deg)) : status;
}

/** @brief Callback validating maximum satellite elevation angle (`[-90..90]` deg). */
castle::status cb_max_elevation(const scalar_value& val, config_batch& batch) noexcept
{
    int8_t deg = 0;
    const castle::status status = val.as_int_range<int8_t>(-90, 90, deg);
    return (status == castle::status::ok) ? batch.set_max_elevation(data::elevation_degrees(deg)) : status;
}

/** @brief Callback staging minimum satellite `C/N0` threshold (`[0..63]` dB-Hz). */
castle::status cb_min_cno(const scalar_value& val, config_batch& batch) noexcept
{
    uint8_t cno = 0U;
    const castle::status status = val.as_int_range<uint8_t>(0U, 63U, cno);
    return (status == castle::status::ok) ? batch.set_min_cno(data::decibel_hertz(cno)) : status;
}

/** @brief Callback staging minimum satellite count (`[0..64]`). */
castle::status cb_min_svs(const scalar_value& val, config_batch& batch) noexcept
{
    uint8_t count = 0U;
    const castle::status status = val.as_int_range<uint8_t>(0U, 64U, count);
    return (status == castle::status::ok) ? batch.set_min_svs(count) : status;
}

/** @brief Callback staging maximum satellite count (`[1..64]`). */
castle::status cb_max_svs(const scalar_value& val, config_batch& batch) noexcept
{
    uint8_t count = 0U;
    const castle::status status = val.as_int_range<uint8_t>(1U, 64U, count);
    return (status == castle::status::ok) ? batch.set_max_svs(count) : status;
}

/** @brief Callback staging measurement period (`[25..65535]` ms -> `CFG-RATE-MEAS`). */
castle::status cb_meas_rate_ms(const scalar_value& val, config_batch& batch) noexcept
{
    uint16_t period_ms = 0U;
    const castle::status status = val.as_int_range<uint16_t>(25U, 65535U, period_ms);
    return (status == castle::status::ok)
         ? batch.set_meas_period(gnss::milliseconds(static_cast<int64_t>(period_ms)))
         : status;
}

/** @brief Callback staging navigation cycle ratio (`[1..127]` -> `CFG-RATE-NAV`). */
castle::status cb_nav_cycles(const scalar_value& val, config_batch& batch) noexcept
{
    uint16_t cycles = 0U;
    const castle::status status = val.as_int_range<uint16_t>(1U, 127U, cycles);
    return (status == castle::status::ok) ? batch.set_nav_cycles(cycles) : status;
}

/** @brief Callback staging priority navigation output rate (`[0..30]` Hz -> `CFG-RATE-NAV_PRIO`). */
castle::status cb_prio_rate_hz(const scalar_value& val, config_batch& batch) noexcept
{
    uint8_t hz = 0U;
    const castle::status status = val.as_int_range<uint8_t>(0U, 30U, hz);
    return (status == castle::status::ok) ? batch.set_priority_nav_rate(data::hertz_u8(hz)) : status;
}

/** @brief Template callback staging periodic output rate (`[0..255]`) of `Msg` on `Port`. */
template <ubx_output_msg Msg, port_index Port>
castle::status cb_msg_rate(const scalar_value& val, config_batch& batch) noexcept
{
    uint8_t rate = 0U;
    const castle::status status = val.as_int_range<uint8_t>(0U, 255U, rate);
    return (status == castle::status::ok) ? batch.set_message_rate(Msg, Port, rate) : status;
}

/** @brief Callback staging master sensor-fusion enable switch (`CFG-SFCORE-USE_SF`). */
castle::status cb_sensor_fusion(const scalar_value& val, config_batch& batch) noexcept
{
    bool flag = false;
    const castle::status status = val.as_bool(flag);
    return (status == castle::status::ok) ? batch.set_sensor_fusion(flag) : status;
}

/** @brief Generic template callback staging any 1-bit boolean UBX configuration `KeyId`. */
template <uint32_t KeyId>
castle::status cb_bool_key(const scalar_value& val, config_batch& batch) noexcept
{
    bool flag = false;
    const castle::status status = val.as_bool(flag);
    return (status == castle::status::ok)
         ? batch.add(KeyId, hal::ubx_controller::config_value(flag))
         : status;
}

/**
 * @brief Master `.rodata` table pairing every `keys::*` default key with its fixed UBX callback.
 *
 * Indexed directly by `static_cast<size_type>(target.id)` (`static_assert` verified below).
 */
constexpr default_binding_entry k_default_bindings[binding_count] = {
    {keys::layers,                  &cb_layers},

    {keys::gps_enable,              &cb_constellation<constellation::gps>},
    {keys::sbas_enable,             &cb_constellation<constellation::sbas>},
    {keys::galileo_enable,          &cb_constellation<constellation::galileo>},
    {keys::beidou_enable,           &cb_constellation<constellation::beidou>},
    {keys::qzss_enable,             &cb_constellation<constellation::qzss>},
    {keys::glonass_enable,          &cb_constellation<constellation::glonass>},
    {keys::navic_enable,            &cb_constellation<constellation::navic>},

    {keys::gps_l1ca,                &cb_signal<signal_band::gps_l1ca>},
    {keys::gps_l2c,                 &cb_signal<signal_band::gps_l2c>},
    {keys::gps_l5,                  &cb_signal<signal_band::gps_l5>},
    {keys::sbas_l1ca,               &cb_signal<signal_band::sbas_l1ca>},
    {keys::gal_e1,                  &cb_signal<signal_band::gal_e1>},
    {keys::gal_e5a,                 &cb_signal<signal_band::gal_e5a>},
    {keys::gal_e5b,                 &cb_signal<signal_band::gal_e5b>},
    {keys::bds_b1,                  &cb_signal<signal_band::bds_b1i>},
    {keys::bds_b1c,                 &cb_signal<signal_band::bds_b1c>},
    {keys::bds_b2,                  &cb_signal<signal_band::bds_b2i>},
    {keys::bds_b5,                  &cb_signal<signal_band::bds_b2a>},
    {keys::qzss_l1ca,               &cb_signal<signal_band::qzss_l1ca>},
    {keys::qzss_l1s,                &cb_signal<signal_band::qzss_l1s>},
    {keys::qzss_l2c,                &cb_signal<signal_band::qzss_l2c>},
    {keys::qzss_l5,                 &cb_signal<signal_band::qzss_l5>},
    {keys::glo_l1,                  &cb_signal<signal_band::glo_l1>},
    {keys::glo_l2,                  &cb_signal<signal_band::glo_l2>},
    {keys::navic_l5,                &cb_signal<signal_band::navic_l5>},

    {keys::min_elevation_deg,       &cb_min_elevation},
    {keys::max_elevation_deg,       &cb_max_elevation},
    {keys::min_cno_dbhz,            &cb_min_cno},
    {keys::min_svs,                 &cb_min_svs},
    {keys::max_svs,                 &cb_max_svs},

    {keys::meas_rate_ms,            &cb_meas_rate_ms},
    {keys::nav_rate_cycles,         &cb_nav_cycles},
    {keys::prio_rate_hz,            &cb_prio_rate_hz},
    {keys::msgout_nav_pvt_uart1,    &cb_msg_rate<ubx_output_msg::nav_pvt, 0U>},
    {keys::msgout_nav_pvt_uart2,    &cb_msg_rate<ubx_output_msg::nav_pvt, 1U>},
    {keys::msgout_nav_sat_uart1,    &cb_msg_rate<ubx_output_msg::nav_sat, 0U>},
    {keys::msgout_nav_sat_uart2,    &cb_msg_rate<ubx_output_msg::nav_sat, 1U>},
    {keys::msgout_nav_dop_uart1,    &cb_msg_rate<ubx_output_msg::nav_dop, 0U>},
    {keys::msgout_nav_dop_uart2,    &cb_msg_rate<ubx_output_msg::nav_dop, 1U>},
    {keys::msgout_nav_sig_uart1,    &cb_msg_rate<ubx_output_msg::nav_sig, 0U>},
    {keys::msgout_nav_sig_uart2,    &cb_msg_rate<ubx_output_msg::nav_sig, 1U>},
    {keys::msgout_nav_att_uart1,    &cb_msg_rate<ubx_output_msg::nav_att, 0U>},
    {keys::msgout_nav_att_uart2,    &cb_msg_rate<ubx_output_msg::nav_att, 1U>},
    {keys::msgout_esf_ins_uart1,    &cb_msg_rate<ubx_output_msg::esf_ins, 0U>},
    {keys::msgout_esf_ins_uart2,    &cb_msg_rate<ubx_output_msg::esf_ins, 1U>},
    {keys::msgout_esf_status_uart1, &cb_msg_rate<ubx_output_msg::esf_status, 0U>},
    {keys::msgout_esf_status_uart2, &cb_msg_rate<ubx_output_msg::esf_status, 1U>},

    {keys::sensor_fusion,           &cb_sensor_fusion},
    {keys::sf_imu_enable,           &cb_bool_key<key_sfimu_imu_en>},
    {keys::sf_imu_auto_align,       &cb_bool_key<key_sfimu_auto_mntalg_ena>},
    {keys::sf_use_speed,            &cb_bool_key<key_sfodo_use_speed>},
    {keys::sf_wheel_tick_pin,       &cb_bool_key<key_sfodo_use_wt_pin>},
    {keys::sf_combine_ticks,        &cb_bool_key<key_sfodo_combine_ticks>},
};

/**
 * @brief Compile-time verifier ensuring `k_default_bindings[i].target.id == i` with non-null pointers.
 * @return `true` if every slot matches `target_id` order and has valid name and callback pointers.
 */
constexpr bool validate_default_bindings() noexcept
{
    for (castle::size_type idx = 0U; idx < binding_count; ++idx)
    {
        if ((static_cast<castle::size_type>(k_default_bindings[idx].target.id) != idx)
            || (k_default_bindings[idx].target.name == nullptr)
            || (k_default_bindings[idx].callback == nullptr))
        {
            return false;
        }
    }
    return true;
}

static_assert(validate_default_bindings(),
              "k_default_bindings must match target_id declaration order 1-to-1");

/**
 * @brief Determines whether `payload` should be parsed as JSON or XML.
 * @param payload Raw inbound configuration text.
 * @param hint Explicit caller format override or `payload_format::auto_detect`.
 * @return Resolved `json` / `xml` format, or `auto_detect` when `payload` starts with neither `'{'` nor `'<'`.
 */
payload_format resolve_format(string_view payload, payload_format hint) noexcept
{
    if (hint != payload_format::auto_detect)
    {
        return hint;
    }
    const string_view trimmed = trim_ascii(payload);
    if (!trimmed.empty())
    {
        if (trimmed[0U] == '{')
        {
            return payload_format::json;
        }
        if (trimmed[0U] == '<')
        {
            return payload_format::xml;
        }
    }
    return payload_format::auto_detect;
}

// -----------------------------------------------------------------------------
// Multi-Layer Key Path Parsing & Canonicalization
// -----------------------------------------------------------------------------

/** @brief Sentinel indicating a path segment has no `[index]` subscript. */
constexpr castle::size_type step_unindexed = static_cast<castle::size_type>(-1);
/** @brief Maximum path steps per key (DOM depth plus optional root prefix, attribute, and chained indices). */
constexpr castle::size_type max_path_steps = static_cast<castle::size_type>(GNSS_CFG_REMOTE_CONFIG_MAX_DEPTH) + 4U;

/**
 * @brief Single navigation step of a parsed multi-layer JSON/XML key path.
 */
struct path_step
{
    string_view name{};                       /**< Object/element/attribute name (empty only for chained `[i][j]` steps). */
    castle::size_type index = step_unindexed; /**< Optional 0-based array or N-th XML sibling index. */
    bool is_attribute = false;                /**< `true` when prefixed with `'@'` (always terminal and unindexed). */
};

/**
 * @brief Fixed-capacity sequence of `path_step`s produced by `parse_key_path()`.
 */
struct parsed_key_path
{
    castle::dsa::array<path_step, max_path_steps> steps{}; /**< Parsed steps in root-to-leaf order. */
    castle::size_type count = 0U;                          /**< Number of active steps in `steps`. */
};

/**
 * @brief Checks whether `text` contains embedded ASCII whitespace characters.
 * @param text Trimmed key path candidate.
 * @return `true` if any space, tab, CR, or LF appears inside `text`.
 */
bool contains_path_whitespace(string_view text) noexcept
{
    for (castle::size_type i = 0U; i < text.size(); ++i)
    {
        const char ch = text[i];
        if ((ch == ' ') || (ch == '\t') || (ch == '\r') || (ch == '\n'))
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief Validates an attribute name following `'@'` (non-empty and free of path/index delimiters).
 * @param text Candidate attribute identifier slice.
 * @return `true` when `text` is a valid terminal attribute name.
 */
bool is_valid_attr_name(string_view text) noexcept
{
    if (text.empty())
    {
        return false;
    }
    for (castle::size_type i = 0U; i < text.size(); ++i)
    {
        const char ch = text[i];
        if ((ch == '.') || (ch == '/') || (ch == '@') || (ch == '[') || (ch == ']'))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Parses one `[N]` 0-based non-negative decimal subscript starting at `text[cursor]`.
 *
 * @param text Full key path string being tokenized.
 * @param[in,out] cursor Input index of `'['`; advanced one past the closing `']'` on success.
 * @param[out] index_out Decoded 0-based index (`< step_unindexed`).
 * @return `true` on valid `[digits]`, `false` on empty `[]`, non-digits, missing `']'`, or overflow.
 */
bool parse_bracket_index(string_view text,
                         castle::size_type& cursor,
                         castle::size_type& index_out) noexcept
{
    if ((cursor >= text.size()) || (text[cursor] != '['))
    {
        return false;
    }
    ++cursor;
    const castle::size_type start = cursor;
    while ((cursor < text.size()) && (text[cursor] >= '0') && (text[cursor] <= '9'))
    {
        ++cursor;
    }
    if ((cursor == start) || (cursor >= text.size()) || (text[cursor] != ']'))
    {
        return false;
    }
    uint64_t parsed = 0U;
    const string_view digits = text.substr(start, cursor - start);
    // Reserve `step_unindexed` (`size_type(-1)`) as the "no subscript" sentinel.
    if (!hal::ubx_config_file::parse_number(digits, parsed)
        || (parsed >= static_cast<uint64_t>(step_unindexed)))
    {
        return false;
    }
    ++cursor;
    index_out = static_cast<castle::size_type>(parsed);
    return true;
}

/**
 * @brief Tokenizes and validates a single- or multi-layer key path into `out` without heap allocation.
 *
 * Accepts `.` and `/` hierarchy separators, optional single leading `/`, `[N]` subscripts
 * (including multidimensional `matrix[0][1]`), and terminal `@attribute` selectors
 * (`a.b@attr`, `a.b.@attr`, or `@attr`).
 *
 * @param raw_key Raw caller key or multi-layer path view.
 * @param[out] out Populated `parsed_key_path` on `status::ok`.
 * @return `ok` on valid syntax within `max_path_steps`, or `invalid_argument` otherwise.
 */
castle::status parse_key_path(string_view raw_key, parsed_key_path& out) noexcept
{
    out = parsed_key_path{};
    string_view trimmed = trim_ascii(raw_key);
    if (trimmed.empty() || contains_path_whitespace(trimmed))
    {
        return castle::status::invalid_argument;
    }
    // Allow a single leading `'/'` (e.g. `"/configs/gnss/min_cno"`), rejecting `"/"`, `"//"`, or `"/."`.
    if (trimmed[0U] == '/')
    {
        trimmed = trimmed.substr(1U);
        if (trimmed.empty() || (trimmed[0U] == '/') || (trimmed[0U] == '.'))
        {
            return castle::status::invalid_argument;
        }
    }
    if (trimmed[0U] == '.')
    {
        return castle::status::invalid_argument;
    }

    castle::size_type cursor = 0U;
    while (cursor < trimmed.size())
    {
        // `'@'` introduces a terminal attribute selector; no further child segments or `[index]` may follow.
        if (trimmed[cursor] == '@')
        {
            ++cursor;
            const string_view attr_name = trimmed.substr(cursor);
            if (!is_valid_attr_name(attr_name) || (out.count >= max_path_steps))
            {
                return castle::status::invalid_argument;
            }
            path_step attr_step{};
            attr_step.name = attr_name;
            attr_step.is_attribute = true;
            out.steps[out.count++] = attr_step;
            cursor = trimmed.size();
            break;
        }

        const castle::size_type name_start = cursor;
        while (cursor < trimmed.size())
        {
            const char ch = trimmed[cursor];
            if ((ch == '.') || (ch == '/') || (ch == '[') || (ch == ']') || (ch == '@'))
            {
                break;
            }
            ++cursor;
        }
        // Unmatched closing `']'` outside `[N]` is malformed.
        if ((cursor < trimmed.size()) && (trimmed[cursor] == ']'))
        {
            return castle::status::invalid_argument;
        }

        // Reject empty segments (`"a..b"`, `"a//b"`, `"[0].a"`) and path-step overflow.
        const string_view seg_name = trimmed.substr(name_start, cursor - name_start);
        if (seg_name.empty() || (out.count >= max_path_steps))
        {
            return castle::status::invalid_argument;
        }

        const castle::size_type step_idx = out.count++;
        path_step seg_step{};
        seg_step.name = seg_name;
        out.steps[step_idx] = seg_step;

        if ((cursor < trimmed.size()) && (trimmed[cursor] == '['))
        {
            castle::size_type first_index = 0U;
            if (!parse_bracket_index(trimmed, cursor, first_index))
            {
                return castle::status::invalid_argument;
            }
            out.steps[step_idx].index = first_index;

            // Emit chained subscripts (`matrix[0][1]`) as unnamed array-indexing steps.
            while ((cursor < trimmed.size()) && (trimmed[cursor] == '['))
            {
                if (out.count >= max_path_steps)
                {
                    return castle::status::invalid_argument;
                }
                castle::size_type chained_index = 0U;
                if (!parse_bracket_index(trimmed, cursor, chained_index))
                {
                    return castle::status::invalid_argument;
                }
                path_step idx_step{};
                idx_step.index = chained_index;
                out.steps[out.count++] = idx_step;
            }
        }

        if (cursor == trimmed.size())
        {
            break;
        }
        // Inline `'@'` after segment/index (`"gps@enabled"`) is consumed on the next loop iteration.
        if (trimmed[cursor] == '@')
        {
            continue;
        }
        if ((trimmed[cursor] == '.') || (trimmed[cursor] == '/'))
        {
            ++cursor;
            // Reject trailing separator (`"a.b."` or `"a/b/"`).
            if (cursor == trimmed.size())
            {
                return castle::status::invalid_argument;
            }
            continue;
        }
        // Reject trailing characters immediately after `']'` without a separator (`"arr[0]extra"`).
        return castle::status::invalid_argument;
    }

    return (out.count > 0U) ? castle::status::ok : castle::status::invalid_argument;
}

/**
 * @brief Parses `raw_key` and formats its canonical normalized string into `canonical_out`.
 *
 * Normalizes `/` to `.`, strips leading `/` and redundant `.` before `@`, and formats numeric
 * indices without leading zeros (`"/a/b[00].@c"` -> `"a.b[0]@c"`).
 *
 * @param raw_key Raw caller key or multi-layer path view.
 * @param[out] parsed_out Receives tokenized steps on `status::ok`.
 * @param[out] canonical_out Receives normalized canonical path (`<= max_key_name_length` bytes).
 * @return `ok` on success, or `invalid_argument` if malformed or longer than `max_key_name_length`.
 */
castle::status canonicalize_key_path(string_view raw_key,
                                     parsed_key_path& parsed_out,
                                     remote_config::key_name_string& canonical_out) noexcept
{
    canonical_out.clear();
    const castle::status parsed = parse_key_path(raw_key, parsed_out);
    if (parsed != castle::status::ok)
    {
        return parsed;
    }

    // Extra 8-byte headroom lets `builder` distinguish exact `max_key_name_length` from overflow.
    castle::string_builder<remote_config::max_key_name_length + 8U> builder;
    for (castle::size_type i = 0U; i < parsed_out.count; ++i)
    {
        const path_step& step = parsed_out.steps[i];
        if (step.is_attribute)
        {
            builder.append('@');
            builder.append(step.name);
            continue;
        }
        if (!step.name.empty())
        {
            if (i > 0U)
            {
                builder.append('.');
            }
            builder.append(step.name);
        }
        if (step.index != step_unindexed)
        {
            builder.append('[');
            builder.append(step.index);
            builder.append(']');
        }
    }

    if (builder.truncated() || (builder.size() > remote_config::max_key_name_length))
    {
        return castle::status::invalid_argument;
    }
    return canonical_out.assign(builder.view());
}

/**
 * @brief Tests whether two parsed key paths refer to the same logical configuration field.
 *
 * Compares `(name, index)` across all steps while intentionally ignoring `is_attribute` so
 * `"a.b@enabled"` and `"a.b.enabled"` (or `"@layer"` and `"layer"`) cannot both be bound to
 * different targets and match the same XML attribute or JSON member.
 *
 * @param lhs First parsed key path.
 * @param rhs Second parsed key path.
 * @return `true` if both paths have identical step count, names, and indices.
 */
bool paths_collide(const parsed_key_path& lhs, const parsed_key_path& rhs) noexcept
{
    if (lhs.count != rhs.count)
    {
        return false;
    }
    for (castle::size_type i = 0U; i < lhs.count; ++i)
    {
        if ((lhs.steps[i].name != rhs.steps[i].name)
            || (lhs.steps[i].index != rhs.steps[i].index))
        {
            return false;
        }
    }
    return true;
}
} // namespace

// =============================================================================
// scalar_value & config_batch
// =============================================================================

namespace remote_config_types
{

scalar_value scalar_value::from_bool(bool value) noexcept
{
    scalar_value out{};
    out.kind_ = token_kind::boolean;
    out.bool_value_ = value;
    out.text_ = value ? string_view("true") : string_view("false");
    return out;
}

scalar_value scalar_value::from_number(castle::dsa::string_view text) noexcept
{
    scalar_value out{};
    out.kind_ = token_kind::number;
    out.text_ = trim_ascii(text);
    return out;
}

scalar_value scalar_value::from_text(castle::dsa::string_view text) noexcept
{
    scalar_value out{};
    out.kind_ = token_kind::text;
    out.text_ = trim_ascii(text);
    return out;
}

castle::status scalar_value::as_bool(bool& out) const noexcept
{
    if (kind_ == token_kind::boolean)
    {
        out = bool_value_;
        return castle::status::ok;
    }
    if (text_.empty())
    {
        return castle::status::invalid_argument;
    }
    if ((text_ == string_view("1"))
        || equal_ignore_case(text_, string_view("true"))
        || equal_ignore_case(text_, string_view("on"))
        || equal_ignore_case(text_, string_view("enable"))
        || equal_ignore_case(text_, string_view("enabled")))
    {
        out = true;
        return castle::status::ok;
    }
    if ((text_ == string_view("0"))
        || equal_ignore_case(text_, string_view("false"))
        || equal_ignore_case(text_, string_view("off"))
        || equal_ignore_case(text_, string_view("disable"))
        || equal_ignore_case(text_, string_view("disabled")))
    {
        out = false;
        return castle::status::ok;
    }
    return castle::status::parse_error;
}

castle::status scalar_value::as_int64(int64_t& out) const noexcept
{
    if ((kind_ == token_kind::boolean) || text_.empty())
    {
        return castle::status::invalid_argument;
    }
    // Parse `"0x..."` hex tokens as unsigned first, rejecting values above `INT64_MAX`.
    if ((text_.size() > 2U) && (text_[0U] == '0') && ((text_[1U] == 'x') || (text_[1U] == 'X')))
    {
        uint64_t raw = 0U;
        if (!hal::ubx_config_file::parse_number(text_, raw)
            || (raw > static_cast<uint64_t>(castle::numeric_limits<int64_t>::max())))
        {
            return castle::status::parse_error;
        }
        out = static_cast<int64_t>(raw);
        return castle::status::ok;
    }
    return castle::serialization::ini::parse_integer(text_, out);
}

castle::status scalar_value::as_uint64(uint64_t& out) const noexcept
{
    if ((kind_ == token_kind::boolean) || text_.empty() || (text_[0U] == '-'))
    {
        return castle::status::invalid_argument;
    }
    if (!hal::ubx_config_file::parse_number(text_, out))
    {
        return castle::status::parse_error;
    }
    return castle::status::ok;
}

config_batch::config_batch(uint8_t default_layers) noexcept
    : layers_(default_layers)
{
}

void config_batch::reset(uint8_t default_layers) noexcept
{
    entries_.clear();
    layers_ = default_layers;
}

castle::status config_batch::set_layers(uint8_t layer_mask) noexcept
{
    // Require at least one valid layer bit (`RAM|BBR|FLASH`) and zero undefined upper bits.
    if (((layer_mask & valid_layers_mask) == 0U)
        || ((layer_mask & static_cast<uint8_t>(~valid_layers_mask)) != 0U))
    {
        return castle::status::invalid_argument;
    }
    layers_ = layer_mask;
    return castle::status::ok;
}

castle::dsa::array_view<const config_batch::entry> config_batch::entries() const noexcept
{
    return castle::dsa::array_view<const entry>(entries_.data(), entries_.size());
}

castle::status config_batch::add(uint32_t key_id, value_type value) noexcept
{
    return hal::ubx_config_file::upsert(entries_, key_id, value);
}

castle::status config_batch::add_named(castle::dsa::string_view key_name, value_type value) noexcept
{
    uint32_t key_id = 0U;
    if (!hal::ubx_config_file::parse_key(trim_ascii(key_name), key_id))
    {
        return castle::status::not_found;
    }
    return add(key_id, value);
}

castle::status config_batch::set_constellation(constellation system, bool enable) noexcept
{
    uint32_t key_id = 0U;
    if (!constellation_key(system, key_id))
    {
        return castle::status::invalid_argument;
    }
    return add(key_id, value_type(enable));
}

castle::status config_batch::set_signal(signal_band band, bool enable) noexcept
{
    uint32_t key_id = 0U;
    if (!signal_band_key(band, key_id))
    {
        return castle::status::invalid_argument;
    }
    return add(key_id, value_type(enable));
}

castle::status config_batch::set_min_elevation(data::elevation_degrees min_elev) noexcept
{
    const int8_t deg = min_elev.value();
    if ((deg < -90) || (deg > 90))
    {
        return castle::status::out_of_range;
    }
    return add(key_navspg_infil_minelev, value_type(deg));
}

castle::status config_batch::set_max_elevation(data::elevation_degrees max_elev) noexcept
{
    const int8_t deg = max_elev.value();
    if ((deg < -90) || (deg > 90))
    {
        return castle::status::out_of_range;
    }
    // u-blox Gen9/10 exposes only `INFIL_MINELEV`; `90` deg is accepted as an unconstrained ceiling.
    if (deg < 90)
    {
        log::warning(tag, "u-blox CFG-VALSET has no maximum elevation key (requested ",
                     static_cast<int>(deg), " deg < 90 deg)");
        return castle::status::unsupported;
    }
    return castle::status::ok;
}

castle::status config_batch::set_min_cno(data::decibel_hertz min_cno) noexcept
{
    if (min_cno.value() > 63U)
    {
        return castle::status::out_of_range;
    }
    return add(key_navspg_infil_mincno, value_type(min_cno.value()));
}

castle::status config_batch::set_min_svs(uint8_t min_svs) noexcept
{
    if (min_svs > 64U)
    {
        return castle::status::out_of_range;
    }
    return add(key_navspg_infil_minsvs, value_type(min_svs));
}

castle::status config_batch::set_max_svs(uint8_t max_svs) noexcept
{
    if ((max_svs == 0U) || (max_svs > 64U))
    {
        return castle::status::out_of_range;
    }
    return add(key_navspg_infil_maxsvs, value_type(max_svs));
}

castle::status config_batch::set_sv_limits(uint8_t min_svs, uint8_t max_svs) noexcept
{
    if (min_svs > max_svs)
    {
        return castle::status::invalid_argument;
    }
    const castle::status first = set_min_svs(min_svs);
    return (first == castle::status::ok) ? set_max_svs(max_svs) : first;
}

castle::status config_batch::set_meas_period(gnss::milliseconds period) noexcept
{
    if ((period.count() < 25) || (period.count() > 65535))
    {
        return castle::status::out_of_range;
    }
    return add(key_rate_meas, value_type(static_cast<uint16_t>(period.count())));
}

castle::status config_batch::set_nav_cycles(uint16_t cycles) noexcept
{
    if ((cycles == 0U) || (cycles > 127U))
    {
        return castle::status::out_of_range;
    }
    return add(key_rate_nav, value_type(cycles));
}

castle::status config_batch::set_navigation_rate(gnss::milliseconds meas_period, uint16_t nav_cycles) noexcept
{
    const castle::status first = set_meas_period(meas_period);
    return (first == castle::status::ok) ? set_nav_cycles(nav_cycles) : first;
}

castle::status config_batch::set_priority_nav_rate(data::hertz_u8 rate) noexcept
{
    if (rate.value() > 30U)
    {
        return castle::status::out_of_range;
    }
    return add(key_rate_nav_prio, value_type(rate.value()));
}

castle::status config_batch::set_message_rate(ubx_output_msg msg, port_index port, uint8_t rate) noexcept
{
    uint32_t key_id = 0U;
    if (!message_rate_key(msg, port, key_id))
    {
        return castle::status::invalid_argument;
    }
    return add(key_id, value_type(rate));
}

castle::status config_batch::set_sensor_fusion(bool enable) noexcept
{
    return add(key_sfcore_use_sf, value_type(enable));
}

castle::status config_batch::set_sensor_fusion_options(const sensor_fusion_options& options) noexcept
{
    castle::status status = castle::status::ok;
    if (options.use_sensor_fusion.has_value())
    {
        status = add(key_sfcore_use_sf, value_type(*options.use_sensor_fusion));
    }
    if ((status == castle::status::ok) && options.imu_enabled.has_value())
    {
        status = add(key_sfimu_imu_en, value_type(*options.imu_enabled));
    }
    if ((status == castle::status::ok) && options.imu_auto_align.has_value())
    {
        status = add(key_sfimu_auto_mntalg_ena, value_type(*options.imu_auto_align));
    }
    if ((status == castle::status::ok) && options.use_speed.has_value())
    {
        status = add(key_sfodo_use_speed, value_type(*options.use_speed));
    }
    if ((status == castle::status::ok) && options.use_wheel_tick_pin.has_value())
    {
        status = add(key_sfodo_use_wt_pin, value_type(*options.use_wheel_tick_pin));
    }
    if ((status == castle::status::ok) && options.combine_ticks.has_value())
    {
        status = add(key_sfodo_combine_ticks, value_type(*options.combine_ticks));
    }
    return status;
}

} // namespace remote_config_types

// =============================================================================
// remote_config
// =============================================================================

remote_config::remote_config(const config::remote_config_config& config,
                             data::store& store,
                             hal::gnss_hal& hal) noexcept
    : feature(store, "remote_cfg")
    , config_(config)
    , hal_(hal)
    , batch_scratch_(config.valset_layers)
{
}

castle::status remote_config::init() noexcept
{
    if (!config_.enabled)
    {
        return init_disabled();
    }
    // Attaches zero store observers; uses `feature`'s `event_handler` strictly for async parsing.
    const castle::status status = attach();
    if (status == castle::status::ok)
    {
        log::info(tag, "started (", binding_count, " default keys, max payload ",
                  max_payload_bytes, " B, queue depth ", queue_depth, ")");
    }
    return status;
}

bool remote_config::enabled() const noexcept
{
    return config_.enabled;
}

/**
 * @details Returns the runtime custom override in `bound_keys_[slot_idx]` when non-empty,
 *          otherwise falls back to the `.rodata` default key name in `k_default_bindings`.
 */
castle::dsa::string_view remote_config::active_key_unlocked(castle::size_type slot_idx) const noexcept
{
    if (!bound_keys_[slot_idx].empty())
    {
        return bound_keys_[slot_idx].view();
    }
    return k_default_bindings[slot_idx].target.view();
}

/**
 * @details Clears `bound_keys_[slot_idx]` when `key` matches the built-in default spelling so
 *          default bindings consume zero mutable string storage.
 */
void remote_config::assign_slot_key_unlocked(castle::size_type slot_idx,
                                             castle::dsa::string_view key) noexcept
{
    if (key == k_default_bindings[slot_idx].target.view())
    {
        bound_keys_[slot_idx].clear();
    }
    else
    {
        static_cast<void>(bound_keys_[slot_idx].assign(key));
    }
}
castle::status remote_config::bind_key(castle::dsa::string_view external_key, default_key target) noexcept
{
    const castle::size_type slot_idx = static_cast<castle::size_type>(target.id);
    if (slot_idx >= binding_count)
    {
        return castle::status::invalid_argument;
    }
    // Canonicalize outside `binding_lock_` so malformed paths fail without acquiring the mutex.
    parsed_key_path candidate_path{};
    key_name_string canonical{};
    const castle::status valid = canonicalize_key_path(external_key, candidate_path, canonical);
    if (valid != castle::status::ok)
    {
        return valid;
    }

    castle::sync::scoped_lock guard(binding_lock_);
    for (castle::size_type other = 0U; other < binding_count; ++other)
    {
        if (other == slot_idx)
        {
            continue;
        }
        parsed_key_path other_path{};
        if ((parse_key_path(active_key_unlocked(other), other_path) == castle::status::ok)
            && paths_collide(candidate_path, other_path))
        {
            log::error(tag, "duplicate key binding '", canonical.view(), "' across ",
                       k_default_bindings[slot_idx].target.name, " and ",
                       k_default_bindings[other].target.name);
            return castle::status::already_exists;
        }
    }
    assign_slot_key_unlocked(slot_idx, canonical.view());
    return castle::status::ok;
}

castle::status remote_config::bind_key_by_name(castle::dsa::string_view external_key,
                                               castle::dsa::string_view default_key_name) noexcept
{
    const string_view trimmed_default = trim_ascii(default_key_name);
    if (trimmed_default.empty())
    {
        return castle::status::invalid_argument;
    }
    for (castle::size_type idx = 0U; idx < binding_count; ++idx)
    {
        if (k_default_bindings[idx].target.view() == trimmed_default)
        {
            return bind_key(external_key, k_default_bindings[idx].target);
        }
    }
    return castle::status::not_found;
}

castle::status remote_config::bind_keys(castle::dsa::array_view<const key_binding> bindings) noexcept
{
    if (bindings.empty())
    {
        return castle::status::invalid_argument;
    }
    for (const key_binding& item : bindings)
    {
        if (item.external_key == nullptr)
        {
            return castle::status::invalid_argument;
        }
        const castle::size_type idx = static_cast<castle::size_type>(item.target.id);
        if (idx >= binding_count)
        {
            return castle::status::invalid_argument;
        }
        parsed_key_path check_path{};
        key_name_string check_canonical{};
        const castle::status valid =
            canonicalize_key_path(string_view(item.external_key), check_path, check_canonical);
        if (valid != castle::status::ok)
        {
            return valid;
        }
    }

    castle::sync::scoped_lock guard(binding_lock_);

    // Resolve proposed post-commit key view for any slot (last binding for a repeated target wins).
    auto proposed_raw = [this, &bindings](castle::size_type slot_idx) noexcept -> string_view
    {
        string_view result = active_key_unlocked(slot_idx);
        for (const key_binding& item : bindings)
        {
            if (static_cast<castle::size_type>(item.target.id) == slot_idx)
            {
                result = string_view(item.external_key);
            }
        }
        return result;
    };

    // Reject duplicate external keys across distinct targets before mutating state.
    for (castle::size_type lhs = 0U; lhs < binding_count; ++lhs)
    {
        parsed_key_path lhs_path{};
        if (parse_key_path(proposed_raw(lhs), lhs_path) != castle::status::ok)
        {
            return castle::status::invalid_argument;
        }
        for (castle::size_type rhs = lhs + 1U; rhs < binding_count; ++rhs)
        {
            parsed_key_path rhs_path{};
            if (parse_key_path(proposed_raw(rhs), rhs_path) != castle::status::ok)
            {
                return castle::status::invalid_argument;
            }
            if (paths_collide(lhs_path, rhs_path))
            {
                log::error(tag, "duplicate key binding across ",
                           k_default_bindings[lhs].target.name, " and ",
                           k_default_bindings[rhs].target.name);
                return castle::status::already_exists;
            }
        }
    }

    for (const key_binding& item : bindings)
    {
        parsed_key_path item_path{};
        key_name_string canonical{};
        static_cast<void>(canonicalize_key_path(string_view(item.external_key), item_path, canonical));
        assign_slot_key_unlocked(static_cast<castle::size_type>(item.target.id), canonical.view());
    }
    return castle::status::ok;
}

castle::status remote_config::unbind_key(default_key target) noexcept
{
    const castle::size_type slot_idx = static_cast<castle::size_type>(target.id);
    if (slot_idx >= binding_count)
    {
        return castle::status::invalid_argument;
    }
    parsed_key_path default_path{};
    static_cast<void>(parse_key_path(k_default_bindings[slot_idx].target.view(), default_path));

    castle::sync::scoped_lock guard(binding_lock_);
    // Prevent restoring `target.name` if another slot currently occupies that default key path.
    for (castle::size_type other = 0U; other < binding_count; ++other)
    {
        if (other == slot_idx)
        {
            continue;
        }
        parsed_key_path other_path{};
        if ((parse_key_path(active_key_unlocked(other), other_path) == castle::status::ok)
            && paths_collide(default_path, other_path))
        {
            return castle::status::already_exists;
        }
    }
    bound_keys_[slot_idx].clear();
    return castle::status::ok;
}

void remote_config::reset_key_bindings() noexcept
{
    castle::sync::scoped_lock guard(binding_lock_);
    for (key_name_string& slot : bound_keys_)
    {
        slot.clear();
    }
}

remote_config::key_name_string remote_config::bound_key(default_key target) const noexcept
{
    key_name_string out{};
    const castle::size_type slot_idx = static_cast<castle::size_type>(target.id);
    if (slot_idx >= binding_count)
    {
        return out;
    }
    castle::sync::scoped_lock guard(binding_lock_);
    static_cast<void>(out.assign(active_key_unlocked(slot_idx)));
    return out;
}

castle::status remote_config::submit_config(castle::dsa::string_view payload,
                                            payload_format format,
                                            completion_callback on_complete) noexcept
{
    store_.record_request(data::resource_id::remote_config_apply);
    if (!config_.enabled || !hal_.chip_control_enabled())
    {
        return castle::status::unsupported;
    }
    if (!active())
    {
        return castle::status::invalid_state;
    }
    if (payload.empty())
    {
        return castle::status::invalid_argument;
    }
    if (payload.size() > max_payload_bytes)
    {
        return castle::status::out_of_range;
    }

    {
        castle::sync::scoped_lock guard(queue_lock_);
        // Re-check `active()` under `queue_lock_` to close the race against `on_suspend()` / `on_shutdown()`.
        if (!active())
        {
            return castle::status::invalid_state;
        }
        if (queue_count_ >= queue_depth)
        {
            return castle::status::full;
        }
        queued_payload& slot = queue_slots_[queue_tail_];
        slot.text.clear();
        if (slot.text.assign(payload) != castle::status::ok)
        {
            return castle::status::out_of_range;
        }
        slot.format = format;
        slot.on_complete = CASTLE_MOVE(on_complete);
        queue_tail_ = (queue_tail_ + 1U) % queue_depth;
        ++queue_count_;
    }

    // Coalesce multiple rapid submissions into a single `event_handler` wake-up task.
    if (!process_posted_.exchange(true, castle::memory_order_acq_rel))
    {
        const castle::status posted = post([this]() noexcept { process_pending(); });
        if (posted != castle::status::ok)
        {
            process_posted_.store(false, castle::memory_order_release);
            return posted;
        }
    }
    return castle::status::ok;
}

castle::status remote_config::submit_config_sync(castle::dsa::string_view payload,
                                                payload_format format,
                                                gnss::milliseconds timeout) noexcept
{
    // Stack-resident completion box; safe because `on_suspend()` / `on_shutdown()` drain callbacks before exit.
    struct sync_state_box
    {
        castle::atomic<uint8_t> status{0U};
        castle::atomic<bool> done{false};
    };
    sync_state_box wait_box{};
    sync_state_box* box_ptr = &wait_box;

    const castle::status submitted = submit_config(payload, format, [box_ptr](castle::status outcome) noexcept
    {
        box_ptr->status.store(static_cast<uint8_t>(outcome), castle::memory_order_relaxed);
        box_ptr->done.store(true, castle::memory_order_release);
    });
    if (submitted != castle::status::ok)
    {
        return submitted;
    }

    const bool settled = castle::sync::wait_until([this, box_ptr]() noexcept
    {
        return box_ptr->done.load(castle::memory_order_acquire) || !active();
    }, timeout);
    if (wait_box.done.load(castle::memory_order_acquire))
    {
        return static_cast<castle::status>(wait_box.status.load(castle::memory_order_relaxed));
    }
    // `settled == true` with `done == false` means `!active()` woke the waiter during suspend/shutdown.
    return settled ? castle::status::interrupted : castle::status::time_out;
}

castle::status remote_config::apply_batch(const config_batch& batch,
                                          completion_callback on_complete) noexcept
{
    store_.record_request(data::resource_id::remote_config_apply);
    if (!config_.enabled || !hal_.chip_control_enabled())
    {
        return castle::status::unsupported;
    }
    if (!active())
    {
        return castle::status::invalid_state;
    }
    if (batch.empty())
    {
        return castle::status::invalid_argument;
    }
    const castle::status status = hal_.send_valset(batch.entries(), batch.layers(), CASTLE_MOVE(on_complete));
    if (status == castle::status::ok)
    {
        keys_dispatched_.fetch_add(static_cast<uint32_t>(batch.size()), castle::memory_order_relaxed);
    }
    return status;
}

castle::status remote_config::set_constellation(constellation system,
                                                bool enable,
                                                completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_constellation(system, enable);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_constellations(castle::dsa::array_view<const constellation_toggle> toggles,
                                                 completion_callback on_complete) noexcept
{
    if (toggles.empty())
    {
        return castle::status::invalid_argument;
    }
    config_batch batch(config_.valset_layers);
    for (const constellation_toggle& item : toggles)
    {
        const castle::status built = batch.set_constellation(item.system, item.enable);
        if (built != castle::status::ok)
        {
            return built;
        }
    }
    return apply_batch(batch, CASTLE_MOVE(on_complete));
}

castle::status remote_config::set_signal(signal_band band,
                                         bool enable,
                                         completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_signal(band, enable);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_signals(castle::dsa::array_view<const signal_toggle> toggles,
                                          completion_callback on_complete) noexcept
{
    if (toggles.empty())
    {
        return castle::status::invalid_argument;
    }
    config_batch batch(config_.valset_layers);
    for (const signal_toggle& item : toggles)
    {
        const castle::status built = batch.set_signal(item.band, item.enable);
        if (built != castle::status::ok)
        {
            return built;
        }
    }
    return apply_batch(batch, CASTLE_MOVE(on_complete));
}

castle::status remote_config::set_min_elevation(data::elevation_degrees min_elev,
                                                completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_min_elevation(min_elev);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_max_elevation(data::elevation_degrees max_elev,
                                                completion_callback on_complete) noexcept
{
    if (!config_.enabled || !hal_.chip_control_enabled())
    {
        return castle::status::unsupported;
    }
    if (!active())
    {
        return castle::status::invalid_state;
    }
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_max_elevation(max_elev);
    if (built != castle::status::ok)
    {
        return built;
    }
    const completion_callback notify = CASTLE_MOVE(on_complete);
    if (notify)
    {
        notify(castle::status::ok);
    }
    return castle::status::ok;
}

castle::status remote_config::set_min_cno(data::decibel_hertz min_cno,
                                          completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_min_cno(min_cno);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_sv_limits(uint8_t min_svs,
                                            uint8_t max_svs,
                                            completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_sv_limits(min_svs, max_svs);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_navigation_rate(gnss::milliseconds meas_period,
                                                  uint16_t nav_cycles,
                                                  completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_navigation_rate(meas_period, nav_cycles);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_priority_nav_rate(data::hertz_u8 rate,
                                                    completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_priority_nav_rate(rate);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_message_rate(ubx_output_msg msg,
                                               port_index port,
                                               uint8_t rate,
                                               completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_message_rate(msg, port, rate);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_sensor_fusion(bool enable,
                                                completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_sensor_fusion(enable);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_sensor_fusion_options(const sensor_fusion_options& options,
                                                        completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.set_sensor_fusion_options(options);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

castle::status remote_config::set_ubx_key(castle::dsa::string_view key_name,
                                          hal::ubx_controller::config_value value,
                                          completion_callback on_complete) noexcept
{
    config_batch batch(config_.valset_layers);
    const castle::status built = batch.add_named(key_name, value);
    return (built == castle::status::ok) ? apply_batch(batch, CASTLE_MOVE(on_complete)) : built;
}

uint32_t remote_config::payloads_accepted() const noexcept
{
    return payloads_accepted_.load(castle::memory_order_relaxed);
}

uint32_t remote_config::payloads_rejected() const noexcept
{
    return payloads_rejected_.load(castle::memory_order_relaxed);
}

uint32_t remote_config::keys_dispatched() const noexcept
{
    return keys_dispatched_.load(castle::memory_order_relaxed);
}

void remote_config::on_suspend() noexcept
{
    drain_pending_payloads(castle::status::interrupted);
}

void remote_config::on_shutdown() noexcept
{
    drain_pending_payloads(castle::status::interrupted);
}

/**
 * @details Drains `queue_slots_` FIFO on the `remote_cfg` worker thread, parses each payload into
 *          `batch_scratch_`, and submits one atomic `CFG-VALSET` batch to `hal_`.
 */
void remote_config::process_pending() noexcept
{
    // Clear `process_posted_` before popping so any concurrent producer can schedule a follow-up drain.
    process_posted_.store(false, castle::memory_order_release);

    while (active())
    {
        queued_payload item{};
        bool popped = false;
        {
            castle::sync::scoped_lock guard(queue_lock_);
            if (queue_count_ > 0U)
            {
                item = CASTLE_MOVE(queue_slots_[queue_head_]);
                queue_slots_[queue_head_] = queued_payload{};
                queue_head_ = (queue_head_ + 1U) % queue_depth;
                --queue_count_;
                popped = true;
            }
        }
        if (!popped)
        {
            return;
        }

        batch_scratch_.reset(config_.valset_layers);
        const castle::status parsed = parse_and_build(item.text.view(), item.format, batch_scratch_);
        if (parsed != castle::status::ok)
        {
            payloads_rejected_.fetch_add(1U, castle::memory_order_relaxed);
            log::error(tag, "remote config payload rejected: ", log::to_string(parsed));
            if (item.on_complete)
            {
                item.on_complete(parsed);
            }
            continue;
        }

        // Valid document with zero matched GNSS keys succeeds as a no-op without sending an empty VALSET.
        if (batch_scratch_.empty())
        {
            payloads_accepted_.fetch_add(1U, castle::memory_order_relaxed);
            if (item.on_complete)
            {
                item.on_complete(castle::status::ok);
            }
            continue;
        }

        completion_callback notify = CASTLE_MOVE(item.on_complete);
        const castle::status sent = hal_.send_valset(
            batch_scratch_.entries(),
            batch_scratch_.layers(),
            CASTLE_MOVE(notify));
        if (sent != castle::status::ok)
        {
            payloads_rejected_.fetch_add(1U, castle::memory_order_relaxed);
            log::error(tag, "cannot dispatch CFG-VALSET batch: ", log::to_string(sent));
            // Note: `hal_.send_valset()` leaves `notify` unmoved when queue insertion fails.
            if (notify)
            {
                notify(sent);
            }
            continue;
        }

        payloads_accepted_.fetch_add(1U, castle::memory_order_relaxed);
        keys_dispatched_.fetch_add(static_cast<uint32_t>(batch_scratch_.size()), castle::memory_order_relaxed);
        log::info(tag, "remote config batch queued (", batch_scratch_.size(),
                  " keys, layers ", log::hex(batch_scratch_.layers()), ")");
    }
}

/**
 * @details Pops queued payloads one by one and invokes `cb(reason)` outside `queue_lock_` so
 *          user completion handlers cannot deadlock by calling back into `remote_config`.
 */
void remote_config::drain_pending_payloads(castle::status reason) noexcept
{
    while (true)
    {
        completion_callback cb{nullptr};
        bool found = false;
        {
            castle::sync::scoped_lock guard(queue_lock_);
            while (queue_count_ > 0U)
            {
                queued_payload& slot = queue_slots_[queue_head_];
                const bool has_cb = static_cast<bool>(slot.on_complete);
                if (has_cb)
                {
                    cb = CASTLE_MOVE(slot.on_complete);
                }
                slot = queued_payload{};
                queue_head_ = (queue_head_ + 1U) % queue_depth;
                --queue_count_;
                if (has_cb)
                {
                    found = true;
                    break;
                }
            }
        }
        if (!found)
        {
            break;
        }
        cb(reason);
    }
}

namespace
{

/**
 * @brief Recursively resolves `path.steps[pos .. count-1]` from `current` in `json::document`.
 *
 * Supports nested object navigation, explicit `[index]` array subscripts, chained `[i][j]`
 * multidimensional arrays, unindexed traversal across object arrays, and `@attr` object keys
 * (checking `"@<name>"` first with fallback to `"<name>"`).
 *
 * @tparam JsonDoc `castle::serialization::json::document<...>` instantiation.
 * @tparam NodeBitset `castle::bitset<...>` tracking matched leaf `node_id`s.
 * @param doc Parsed JSON DOM document.
 * @param current Current DOM node handle being inspected.
 * @param path Tokenized multi-layer key path.
 * @param pos Index of the active step in `path.steps`.
 * @param callback Target UBX staging handler invoked for each matched scalar node.
 * @param key_label Canonical key string used in diagnostic log messages.
 * @param[in,out] matched_nodes Bitset preventing duplicate node dispatch across distinct slots.
 * @param[in,out] batch Staging `config_batch` receiving converted UBX entries.
 * @return `ok` on success (including absent optional keys), `already_exists` on duplicate match,
 *         `invalid_config` on non-scalar terminal nodes, or callback validation error.
 */
template <typename JsonDoc, typename NodeBitset>
castle::status resolve_json_path(const JsonDoc& doc,
                                 typename JsonDoc::node_id current,
                                 const parsed_key_path& path,
                                 castle::size_type pos,
                                 static_key_fn callback,
                                 string_view key_label,
                                 NodeBitset& matched_nodes,
                                 config_batch& batch) noexcept
{
    if (current == JsonDoc::npos)
    {
        return castle::status::ok;
    }
    // Base case: all path steps consumed; `current` must be a scalar leaf token.
    if (pos >= path.count)
    {
        scalar_value extracted{};
        switch (doc.kind(current))
        {
            case json::type::boolean:
            {
                bool flag = false;
                static_cast<void>(doc.get_bool(current, flag));
                extracted = scalar_value::from_bool(flag);
                break;
            }
            case json::type::number:
            {
                extracted = scalar_value::from_number(doc.scalar(current));
                break;
            }
            case json::type::string:
            {
                extracted = scalar_value::from_text(doc.scalar(current));
                break;
            }
            case json::type::null_value:
            case json::type::object:
            case json::type::array:
            {
                log::error(tag, "non-scalar JSON value for bound key '", key_label, "'");
                return castle::status::invalid_config;
            }
        }
        if (matched_nodes.test(current))
        {
            log::error(tag, "duplicate JSON node match for key '", key_label, "'");
            return castle::status::already_exists;
        }
        matched_nodes.set(current);
        return callback(extracted, batch);
    }

    const path_step& step = path.steps[pos];
    if (step.is_attribute)
    {
        if (doc.kind(current) != json::type::object)
        {
            return castle::status::ok;
        }
        // Prefer explicit `"@attr"` JSON convention, falling back to plain `"attr"` for XML/JSON parity.
        castle::string_builder<remote_config::max_key_name_length + 2U> prefixed;
        prefixed.append('@');
        prefixed.append(step.name);

        bool found_prefixed = false;
        if (!prefixed.truncated())
        {
            for (typename JsonDoc::node_id child = doc.first_child(current);
                 child != JsonDoc::npos;
                 child = doc.next_sibling(child))
            {
                if (doc.key(child) == prefixed.view())
                {
                    found_prefixed = true;
                    const castle::status status = resolve_json_path(
                        doc, child, path, pos + 1U, callback, key_label, matched_nodes, batch);
                    if (status != castle::status::ok)
                    {
                        return status;
                    }
                }
            }
        }
        if (found_prefixed)
        {
            return castle::status::ok;
        }
        for (typename JsonDoc::node_id child = doc.first_child(current);
             child != JsonDoc::npos;
             child = doc.next_sibling(child))
        {
            if (doc.key(child) == step.name)
            {
                const castle::status status = resolve_json_path(
                    doc, child, path, pos + 1U, callback, key_label, matched_nodes, batch);
                if (status != castle::status::ok)
                {
                    return status;
                }
            }
        }
        return castle::status::ok;
    }

    // Unnamed step represents a chained array subscript (e.g. second `[1]` in `"matrix[0][1]"`).
    if (step.name.empty())
    {
        if (doc.kind(current) == json::type::array)
        {
            const typename JsonDoc::node_id elem = doc.at(current, step.index);
            if (elem != JsonDoc::npos)
            {
                return resolve_json_path(
                    doc, elem, path, pos + 1U, callback, key_label, matched_nodes, batch);
            }
        }
        return castle::status::ok;
    }

    // When `current` is already an array and `step` is unindexed, fan out `step` across elements.
    if (doc.kind(current) == json::type::array)
    {
        if (step.index == step_unindexed)
        {
            for (typename JsonDoc::node_id elem = doc.first_child(current);
                 elem != JsonDoc::npos;
                 elem = doc.next_sibling(elem))
            {
                const castle::status status = resolve_json_path(
                    doc, elem, path, pos, callback, key_label, matched_nodes, batch);
                if (status != castle::status::ok)
                {
                    return status;
                }
            }
        }
        return castle::status::ok;
    }

    if (doc.kind(current) != json::type::object)
    {
        return castle::status::ok;
    }

    for (typename JsonDoc::node_id child = doc.first_child(current);
         child != JsonDoc::npos;
         child = doc.next_sibling(child))
    {
        if (doc.key(child) != step.name)
        {
            continue;
        }
        if (step.index != step_unindexed)
        {
            if (doc.kind(child) != json::type::array)
            {
                // Terminal `key[i]` bound to a scalar/object is malformed; non-terminal skips non-array branch.
                if (pos + 1U >= path.count)
                {
                    log::error(tag, "expected JSON array for indexed key '", key_label, "'");
                    return castle::status::invalid_config;
                }
                continue;
            }
            const typename JsonDoc::node_id elem = doc.at(child, step.index);
            if (elem != JsonDoc::npos)
            {
                const castle::status status = resolve_json_path(
                    doc, elem, path, pos + 1U, callback, key_label, matched_nodes, batch);
                if (status != castle::status::ok)
                {
                    return status;
                }
            }
            continue;
        }

        // Unindexed intermediate array (`"profiles.gnss.gps"` where `"profiles"` is `[{...}, {...}]`).
        if ((doc.kind(child) == json::type::array) && ((pos + 1U) < path.count))
        {
            for (typename JsonDoc::node_id elem = doc.first_child(child);
                 elem != JsonDoc::npos;
                 elem = doc.next_sibling(elem))
            {
                const castle::status status = resolve_json_path(
                    doc, elem, path, pos + 1U, callback, key_label, matched_nodes, batch);
                if (status != castle::status::ok)
                {
                    return status;
                }
            }
            continue;
        }

        const castle::status status = resolve_json_path(
            doc, child, path, pos + 1U, callback, key_label, matched_nodes, batch);
        if (status != castle::status::ok)
        {
            return status;
        }
    }
    return castle::status::ok;
}

/**
 * @brief Checks whether an XML element node contains at least one child element node.
 * @param doc Parsed XML DOM document.
 * @param element Element node ID to inspect.
 * @return `true` if `element` has any `xml::type::element` child, `false` otherwise.
 */
template <typename XmlDoc>
bool xml_has_element_child(const XmlDoc& doc, typename XmlDoc::node_id element) noexcept
{
    for (typename XmlDoc::node_id child = doc.first_child(element);
         child != XmlDoc::npos;
         child = doc.next_sibling(child))
    {
        if (doc.kind(child) == xml::type::element)
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief Recursively resolves `path.steps[pos .. count-1]` from element `current` in `xml::document`.
 *
 * Handles nested element hierarchies, repeated sibling tags (both unindexed fan-out and 0-based
 * `tag[N]` selection), explicit `@attribute` leaves, `<entry key|name="..." value="..."/>` tuples,
 * scalar element text (`<min_cno>20</min_cno>`), and plain-dot attribute fallback
 * (`<gps enabled="true"/>` matched by `"....gps.enabled"`).
 *
 * @tparam XmlDoc `castle::serialization::xml::document<...>` instantiation.
 * @tparam NodeBitset `castle::bitset<...>` tracking matched XML `node_id`s.
 * @tparam AttrBitset `castle::bitset<...>` tracking matched XML `attribute_id`s.
 * @param doc Parsed XML DOM document.
 * @param current Current parent XML element node ID.
 * @param path Tokenized multi-layer key path.
 * @param pos Index of the active step in `path.steps`.
 * @param callback Target UBX staging handler invoked for each matched scalar value.
 * @param key_label Canonical key string used in diagnostic log messages.
 * @param[in,out] matched_nodes Bitset recording matched XML element nodes.
 * @param[in,out] matched_attrs Bitset recording matched XML attributes.
 * @param[in,out] matched_any Set to `true` if at least one node or attribute matched `path`.
 * @param[in,out] batch Staging `config_batch` receiving converted UBX entries.
 * @return `ok` on success, `already_exists` on duplicate match, `invalid_config` on malformed leaf,
 *         or callback validation error.
 */
template <typename XmlDoc, typename NodeBitset, typename AttrBitset>
castle::status resolve_xml_path(const XmlDoc& doc,
                                typename XmlDoc::node_id current,
                                const parsed_key_path& path,
                                castle::size_type pos,
                                static_key_fn callback,
                                string_view key_label,
                                NodeBitset& matched_nodes,
                                AttrBitset& matched_attrs,
                                bool& matched_any,
                                config_batch& batch) noexcept
{
    if ((current == XmlDoc::npos) || (pos >= path.count))
    {
        return castle::status::ok;
    }

    const path_step& step = path.steps[pos];
    if (step.name.empty())
    {
        return castle::status::ok;
    }

    // Final path segment: resolve attribute, `<entry key/name="..." value="..."/>`, or scalar element text.
    if ((pos + 1U) == path.count)
    {
        if (step.is_attribute)
        {
            const typename XmlDoc::attribute_id attr = doc.find_attribute(current, step.name);
            if (attr == XmlDoc::attribute_npos)
            {
                return castle::status::ok;
            }
            if (matched_attrs.test(attr))
            {
                log::error(tag, "duplicate XML attribute match for key '", key_label, "'");
                return castle::status::already_exists;
            }
            matched_attrs.set(attr);
            matched_any = true;
            return callback(scalar_value::from_text(doc.attribute_value(attr)), batch);
        }

        bool matched_child = false;
        castle::size_type sibling_idx = 0U;
        for (typename XmlDoc::node_id child = doc.first_child(current);
             child != XmlDoc::npos;
             child = doc.next_sibling(child))
        {
            // Skip indentation whitespace text, CDATA, comments, and processing instructions.
            if (doc.kind(child) != xml::type::element)
            {
                continue;
            }

            // Support `<param key="k" value="v"/>` and `<param name="k" value="v"/>` at any nesting depth.
            if (step.index == step_unindexed)
            {
                typename XmlDoc::attribute_id key_attr_id = doc.find_attribute(child, string_view("key"));
                if (key_attr_id == XmlDoc::attribute_npos)
                {
                    key_attr_id = doc.find_attribute(child, string_view("name"));
                }
                const typename XmlDoc::attribute_id val_attr_id = doc.find_attribute(child, string_view("value"));
                if ((key_attr_id != XmlDoc::attribute_npos) && (val_attr_id != XmlDoc::attribute_npos))
                {
                    if (trim_ascii(doc.attribute_value(key_attr_id)) == step.name)
                    {
                        if (matched_nodes.test(child))
                        {
                            log::error(tag, "duplicate XML key/value match for key '", key_label, "'");
                            return castle::status::already_exists;
                        }
                        // Mark element and both tuple attributes so `validate_xml_strict()` treats them as consumed.
                        matched_nodes.set(child);
                        matched_attrs.set(key_attr_id);
                        matched_attrs.set(val_attr_id);
                        matched_child = true;
                        matched_any = true;
                        const castle::status status =
                            callback(scalar_value::from_text(doc.attribute_value(val_attr_id)), batch);
                        if (status != castle::status::ok)
                        {
                            return status;
                        }
                    }
                    continue;
                }
            }

            if (doc.name(child) != step.name)
            {
                continue;
            }
            // Count matching same-name sibling elements to resolve `tag[index]` selectors.
            const castle::size_type current_idx = sibling_idx++;
            if ((step.index != step_unindexed) && (current_idx != step.index))
            {
                continue;
            }

            if (xml_has_element_child(doc, child))
            {
                log::error(tag, "XML element '<", doc.name(child), ">' is not a scalar leaf for key '",
                           key_label, "'");
                return castle::status::invalid_config;
            }
            string_view text_val{};
            if (doc.get_text(child, text_val) != castle::status::ok)
            {
                log::error(tag, "XML element '<", doc.name(child), ">' missing scalar text");
                return castle::status::invalid_config;
            }
            if (matched_nodes.test(child))
            {
                log::error(tag, "duplicate XML element match for key '", key_label, "'");
                return castle::status::already_exists;
            }
            matched_nodes.set(child);
            matched_child = true;
            matched_any = true;
            const castle::status status = callback(scalar_value::from_text(text_val), batch);
            if (status != castle::status::ok)
            {
                return status;
            }
        }

        // Plain dot-leaf fallback to attribute on `current` (e.g. `<gnss storage_layer="bbr">` or `<gps enabled="true"/>`).
        if (!matched_child && (step.index == step_unindexed))
        {
            const typename XmlDoc::attribute_id attr = doc.find_attribute(current, step.name);
            if (attr != XmlDoc::attribute_npos)
            {
                if (matched_attrs.test(attr))
                {
                    log::error(tag, "duplicate XML attribute match for key '", key_label, "'");
                    return castle::status::already_exists;
                }
                matched_attrs.set(attr);
                matched_any = true;
                return callback(scalar_value::from_text(doc.attribute_value(attr)), batch);
            }
        }
        return castle::status::ok;
    }

    // Intermediate container element step: descend into every matching sibling (or the `step.index`-th one).
    castle::size_type sibling_idx = 0U;
    for (typename XmlDoc::node_id child = doc.first_child(current);
         child != XmlDoc::npos;
         child = doc.next_sibling(child))
    {
        if ((doc.kind(child) != xml::type::element) || (doc.name(child) != step.name))
        {
            continue;
        }
        const castle::size_type current_idx = sibling_idx++;
        if ((step.index != step_unindexed) && (current_idx != step.index))
        {
            continue;
        }
        const castle::status status = resolve_xml_path(
            doc, child, path, pos + 1U, callback, key_label,
            matched_nodes, matched_attrs, matched_any, batch);
        if (status != castle::status::ok)
        {
            return status;
        }
    }
    return castle::status::ok;
}

} // namespace

/**
 * @details Copies all active key bindings into `keys_snapshot_` under `binding_lock_` once so the
 *          entire document is evaluated against a single consistent schema without holding the lock
 *          across DOM parsing.
 */
castle::status remote_config::parse_and_build(castle::dsa::string_view payload,
                                              payload_format format,
                                              config_batch& batch) noexcept
{
    const payload_format detected = resolve_format(payload, format);
    if (detected == payload_format::auto_detect)
    {
        log::error(tag, "unrecognized remote config format (expected JSON object or XML element)");
        return castle::status::parse_error;
    }

    {
        castle::sync::scoped_lock guard(binding_lock_);
        for (castle::size_type idx = 0U; idx < binding_count; ++idx)
        {
            keys_snapshot_[idx].clear();
            static_cast<void>(keys_snapshot_[idx].assign(active_key_unlocked(idx)));
        }
    }

    if (detected == payload_format::json)
    {
        return parse_json_payload(payload, keys_snapshot_, batch);
    }
    return parse_xml_payload(payload, keys_snapshot_, batch);
}

/**
 * @details Parses `payload` into `json_doc_`, resolves each of the `binding_count` active key
 *          paths from the root object, and optionally runs `validate_json_strict()` when
 *          `config_.reject_unknown_keys` is enabled.
 */
castle::status remote_config::parse_json_payload(
    castle::dsa::string_view payload,
    const castle::dsa::array<key_name_string, binding_count>& keys_snapshot,
    config_batch& batch) noexcept
{
    const json::result parsed = json::parse(json_doc_, payload);
    if (!parsed.succeeded())
    {
        log::error(tag, "JSON parse error at ", parsed.line, ":", parsed.column,
                   " (code ", static_cast<uint8_t>(parsed.code), ")");
        return parsed.status;
    }
    const json_document_type::node_id root = json_doc_.root();
    if ((root == json_document_type::npos) || (json_doc_.kind(root) != json::type::object))
    {
        log::error(tag, "JSON root must be an object");
        return castle::status::invalid_config;
    }

    matched_json_nodes_.reset();
    for (castle::size_type idx = 0U; idx < binding_count; ++idx)
    {
        parsed_key_path path{};
        const string_view key_view = keys_snapshot[idx].view();
        if (parse_key_path(key_view, path) != castle::status::ok)
        {
            return castle::status::invalid_config;
        }
        const castle::status status = resolve_json_path(
            json_doc_, root, path, 0U, k_default_bindings[idx].callback,
            key_view, matched_json_nodes_, batch);
        if (status != castle::status::ok)
        {
            return status;
        }
    }

    if (config_.reject_unknown_keys)
    {
        bool root_has_match = false;
        return validate_json_strict(root, 0U, root_has_match);
    }
    return castle::status::ok;
}

/**
 * @details Walks `json_doc_` in strict mode (`reject_unknown_keys == true`), rejecting any scalar
 *          leaf not marked in `matched_json_nodes_` (`not_found`), `null` (`invalid_config`), or
 *          container subtree with zero matched descendants.
 */
castle::status remote_config::validate_json_strict(json_document_type::node_id node_id,
                                                   castle::size_type depth,
                                                   bool& has_matched_leaf) const noexcept
{
    has_matched_leaf = false;
    if (depth >= max_dom_depth)
    {
        return castle::status::out_of_range;
    }
    for (json_document_type::node_id child = json_doc_.first_child(node_id);
         child != json_document_type::npos;
         child = json_doc_.next_sibling(child))
    {
        if (matched_json_nodes_.test(child))
        {
            has_matched_leaf = true;
            continue;
        }
        const json::type child_kind = json_doc_.kind(child);
        if ((child_kind == json::type::object) || (child_kind == json::type::array))
        {
            bool child_matched = false;
            const castle::status nested = validate_json_strict(child, depth + 1U, child_matched);
            if (nested != castle::status::ok)
            {
                return nested;
            }
            // Container with zero matched descendants is an unrecognized or unsupported field.
            if (!child_matched)
            {
                if (child_kind == json::type::array)
                {
                    log::error(tag, "unsupported JSON value type for key '", json_doc_.key(child), "'");
                    return castle::status::invalid_config;
                }
                log::error(tag, "unknown remote config key '", json_doc_.key(child), "'");
                return castle::status::not_found;
            }
            has_matched_leaf = true;
            continue;
        }
        if (child_kind == json::type::null_value)
        {
            log::error(tag, "unsupported JSON value type for key '", json_doc_.key(child), "'");
            return castle::status::invalid_config;
        }
        log::error(tag, "unknown remote config key '", json_doc_.key(child), "'");
        return castle::status::not_found;
    }
    return castle::status::ok;
}

/**
 * @details Parses `payload` into `xml_doc_`, resolves all active key paths relative to `root`
 *          (with optional root-tag prefix fallback when `steps[0].name == root_name`), and
 *          optionally validates unmatched attributes/leaves under `config_.reject_unknown_keys`.
 */
castle::status remote_config::parse_xml_payload(
    castle::dsa::string_view payload,
    const castle::dsa::array<key_name_string, binding_count>& keys_snapshot,
    config_batch& batch) noexcept
{
    const xml::result parsed = xml::parse(xml_doc_, payload);
    if (!parsed.succeeded())
    {
        log::error(tag, "XML parse error at ", parsed.line, ":", parsed.column,
                   " (code ", static_cast<uint8_t>(parsed.code), ")");
        return parsed.status;
    }
    const xml_document_type::node_id root = xml_doc_.root();
    if (root == xml_document_type::npos)
    {
        log::error(tag, "XML document contains no root element");
        return castle::status::invalid_config;
    }

    matched_xml_nodes_.reset();
    matched_xml_attrs_.reset();
    const string_view root_name = xml_doc_.name(root);

    for (castle::size_type idx = 0U; idx < binding_count; ++idx)
    {
        parsed_key_path path{};
        const string_view key_view = keys_snapshot[idx].view();
        if (parse_key_path(key_view, path) != castle::status::ok)
        {
            return castle::status::invalid_config;
        }
        bool matched_any = false;
        castle::status status = resolve_xml_path(
            xml_doc_, root, path, 0U, k_default_bindings[idx].callback,
            key_view, matched_xml_nodes_, matched_xml_attrs_, matched_any, batch);
        if (status != castle::status::ok)
        {
            return status;
        }
        // Optional root-element prefix: retry at `pos = 1U` when `steps[0]` names the XML root tag.
        if (!matched_any
            && (path.count >= 2U)
            && !path.steps[0U].is_attribute
            && (path.steps[0U].name == root_name)
            && ((path.steps[0U].index == step_unindexed) || (path.steps[0U].index == 0U)))
        {
            status = resolve_xml_path(
                xml_doc_, root, path, 1U, k_default_bindings[idx].callback,
                key_view, matched_xml_nodes_, matched_xml_attrs_, matched_any, batch);
            if (status != castle::status::ok)
            {
                return status;
            }
        }
    }

    if (config_.reject_unknown_keys)
    {
        return validate_xml_strict(root, 0U, true);
    }
    return castle::status::ok;
}

/**
 * @details Walks `xml_doc_` in strict mode (`reject_unknown_keys == true`), rejecting any
 *          attribute not marked in `matched_xml_attrs_` or leaf element not marked in
 *          `matched_xml_nodes_`.
 */
castle::status remote_config::validate_xml_strict(xml_document_type::node_id element_id,
                                                  castle::size_type depth,
                                                  bool is_root) const noexcept
{
    if (depth >= max_dom_depth)
    {
        return castle::status::out_of_range;
    }

    bool has_any_attr = false;
    for (xml_document_type::attribute_id attr = xml_doc_.first_attribute(element_id);
         attr != xml_document_type::attribute_npos;
         attr = xml_doc_.next_attribute(attr))
    {
        has_any_attr = true;
        if (!matched_xml_attrs_.test(attr))
        {
            log::error(tag, "unknown remote config XML attribute '",
                       xml_doc_.attribute_name(attr), "'");
            return castle::status::not_found;
        }
    }

    bool has_element_child = false;
    for (xml_document_type::node_id child = xml_doc_.first_child(element_id);
         child != xml_document_type::npos;
         child = xml_doc_.next_sibling(child))
    {
        if (xml_doc_.kind(child) != xml::type::element)
        {
            continue;
        }
        has_element_child = true;
        if (matched_xml_nodes_.test(child))
        {
            continue;
        }
        const castle::status nested = validate_xml_strict(child, depth + 1U, false);
        if (nested != castle::status::ok)
        {
            return nested;
        }
    }

    // Non-root element with neither child elements nor matched attributes must have been a matched text leaf.
    if (!is_root && !has_element_child && !has_any_attr)
    {
        string_view text_val{};
        if (xml_doc_.get_text(element_id, text_val) != castle::status::ok)
        {
            log::error(tag, "XML element '<", xml_doc_.name(element_id), ">' missing scalar text");
            return castle::status::invalid_config;
        }
        log::error(tag, "unknown remote config key '", xml_doc_.name(element_id), "'");
        return castle::status::not_found;
    }
    return castle::status::ok;
}
} // namespace service
} // namespace gnss
