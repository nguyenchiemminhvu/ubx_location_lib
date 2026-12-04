/**
 * @file nmea_stream.hpp
 * @brief NMEA parser + decoder registry of one receiver port, publishing `nmea_data`.
 *
 * Runs on the port's receiver thread. GGA, RMC, GSA, VTG and GSV are merged per port into one
 * `data::nmea_data` record and published on update. Positions pass through the china_service first.
 */
#ifndef GNSS_HAL_NMEA_STREAM_HPP
#define GNSS_HAL_NMEA_STREAM_HPP

#include "gnss/core/component.hpp"
#include "gnss/data/store.hpp"
#include "gnss/service/china_service.hpp"

#include "castle/core/status.hpp"
#include "castle/sync/atomic.hpp"
#include "castle_ext/parsers/nmea_parser/decoder_registry.hpp"
#include "castle_ext/parsers/nmea_parser/nmea_parser.hpp"

#include <stdint.h>

namespace gnss
{
namespace hal
{

namespace nmea_decoders
{

namespace np = castle::parsers::nmea_parser;

/** @brief Decoder for NMEA 0183 `GGA` (Global Positioning System Fix Data) sentences. */
using gga = np::gga_decoder<>;
/** @brief Decoder for NMEA 0183 `RMC` (Recommended Minimum Specific GNSS Data) sentences. */
using rmc = np::rmc_decoder<>;
/** @brief Decoder for NMEA 0183 `GSA` (GNSS DOP and Active Satellites) sentences. */
using gsa = np::gsa_decoder<>;
/** @brief Decoder for NMEA 0183 `VTG` (Course Over Ground and Ground Speed) sentences. */
using vtg = np::vtg_decoder<>;
/** @brief Decoder for NMEA 0183 `GSV` (GNSS Satellites in View) multi-sentence sequences. */
using gsv = np::gsv_decoder<>;

/** @brief Compile-time NMEA sentence decoder registry dispatching `GGA`, `RMC`, `GSA`, `VTG`, and `GSV`. */
using registry = np::decoder_registry<gga, rmc, gsa, vtg, gsv>;
} // namespace nmea_decoders

/**
 * @brief Per-UART-port NMEA 0183 parser and multi-sentence merger publishing `data::nmea_data`.
 *
 * Runs exclusively on `port_receiver<Port>`'s thread alongside `ubx_stream<Port>` (interleaved
 * binary UBX frames are ignored cleanly). Applies `service::china_service` datum shift to `GGA`
 * and `RMC` coordinates prior to publishing into `data::store`.
 *
 * @tparam Port Logical host UART port index (`0 .. max_ports - 1`).
 */
template <port_index Port>
class nmea_stream final : public core::component<nmea_stream<Port>>
{
    static_assert(Port < max_ports, "port index out of range");

public:
    /**
     * @brief Constructs the port-scoped NMEA stream bound to `store` and `china`.
     *
     * @param store Central data store receiving merged `data::nmea_data` publications on `Port`.
     * @param china Mainland China WGS-84 -> GCJ-02 coordinate transformer.
     */
    nmea_stream(data::store& store, service::china_service& china) noexcept;

    /**
     * @brief Connects sentence decoders, installs checksum-counting parser callbacks, and activates lifecycle.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status init() noexcept;
    /** @brief Marks the stream component suspended. */
    castle::status suspend() noexcept;
    /** @brief Marks the stream component active after `suspend()`. */
    castle::status resume() noexcept;
    /** @brief Marks the stream component stopped during teardown. */
    castle::status shutdown() noexcept;

    /**
     * @brief Feeds a chunk of raw port bytes into the NMEA parser (`port_receiver<Port>` thread).
     *
     * Binary UBX bytes between `'$'` and CR/LF terminators are skipped without stalling UBX decoding.
     *
     * @param data Pointer to raw bytes read from UART or `.rec` replay file.
     * @param size Number of bytes in `data`.
     */
    void feed(const uint8_t* data, castle::size_type size) noexcept;

    /**
     * @brief Discards any partial NMEA sentence, GSV staging buffer, and merged `data::nmea_data` state.
     *
     * Called by `port_receiver<Port>` after every port `(re)open`, baud change, or replay rewind.
     */
    void restart() noexcept;

    /**
     * @brief Returns the cumulative count of decoded NMEA sentences on `Port` (thread-safe).
     *
     * @return Relaxed atomic sentence count (includes checksum-less sentences if accepted by parser).
     */
    uint32_t sentences() const noexcept;

    /**
     * @brief Returns the cumulative count of NMEA framing/checksum errors on `Port` (thread-safe).
     *
     * @return Relaxed atomic error count.
     */
    uint32_t errors() const noexcept;

    /**
     * @brief Returns the count of decoded NMEA sentences carrying an explicit valid `*XX` XOR checksum.
     *
     * Used by `port_receiver` auto-baud verification because checksum-less ASCII fragments can be
     * synthesized accidentally by baud-mismatched line noise.
     *
     * @return Relaxed atomic verified sentence count.
     */
    uint32_t verified() const noexcept;

private:
    /** @brief Merges decoded `GGA` position, altitude, quality, HDOP, and SV count into `data_` and publishes. */
    void on_gga(const castle::protocols::nmea::messages::gga& message) noexcept;
    /** @brief Merges decoded `RMC` status, position, ground speed, course, and UTC date/time into `data_` and publishes. */
    void on_rmc(const castle::protocols::nmea::messages::rmc& message) noexcept;
    /** @brief Merges decoded `GSA` fix mode and PDOP/HDOP/VDOP into `data_` and publishes. */
    void on_gsa(const castle::protocols::nmea::messages::gsa& message) noexcept;
    /** @brief Merges decoded `VTG` true/magnetic course and knots/km/h ground speed into `data_` and publishes. */
    void on_vtg(const castle::protocols::nmea::messages::vtg& message) noexcept;
    /** @brief Stages multi-part `GSV` sky-view sentences and publishes `data_` once the final part arrives. */
    void on_gsv(const castle::protocols::nmea::messages::gsv& message) noexcept;
    /** @brief Stores raw WGS-84 coordinates and populates consumer `position` + `coordinate_datum` via `china_`. */
    void update_position(double latitude, double longitude) noexcept;
    /** @brief Stamps `source_port`, `received_at`, `talker`, and `fix_valid`, then publishes `data_` onto `Port`. */
    void publish(castle::dsa::string_view talker) noexcept;

    /** @brief Central data store receiving `data::nmea_data` snapshots. */
    data::store& store_;
    /** @brief Mainland China WGS-84 -> GCJ-02 transformer. */
    service::china_service& china_;

    /** @brief Stateful byte-by-byte NMEA 0183 framing and XOR checksum parser. */
    castle::parsers::nmea_parser::nmea_parser<> parser_{};
    /** @brief Registry of typed `GGA`/`RMC`/`GSA`/`VTG`/`GSV` decoders. */
    nmea_decoders::registry registry_{};
    /** @brief Callback connection for `GGA` sentences. */
    nmea_decoders::gga::connection_type gga_connection_{};
    /** @brief Callback connection for `RMC` sentences. */
    nmea_decoders::rmc::connection_type rmc_connection_{};
    /** @brief Callback connection for `GSA` sentences. */
    nmea_decoders::gsa::connection_type gsa_connection_{};
    /** @brief Callback connection for `VTG` sentences. */
    nmea_decoders::vtg::connection_type vtg_connection_{};
    /** @brief Callback connection for `GSV` sentences. */
    nmea_decoders::gsv::connection_type gsv_connection_{};

    /** @brief Per-port merged NMEA output state owned by the receiver thread. */
    data::nmea_data data_{};        // receiver-thread merge state
    /** @brief Staging vector collecting satellites across `1..num_msgs` of an in-progress `GSV` burst. */
    castle::dsa::vector<data::nmea_satellite, data::max_satellites> gsv_staging_{};
    /** @brief Talker ID (`"GP"`, `"GL"`, `"GA"`, `"GB"`, ...) of the active `GSV` sequence. */
    castle::dsa::string<4U> gsv_talker_{};
    /** @brief Total `num_msgs` expected in the current `GSV` sequence (`0` when no sequence is active). */
    uint8_t gsv_expected_msgs_ = 0U;
    /** @brief `msg_num` of the most recently accepted `GSV` sentence in the active sequence. */
    uint8_t gsv_last_msg_ = 0U;
    /** @brief `sats_in_view` header value latched from sentence `1` of the active `GSV` sequence. */
    uint8_t gsv_in_view_ = 0U;
    /** @brief True when the latest `GGA` sentence reported a non-zero fix quality. */
    bool gga_valid_ = false;
    /** @brief True when the latest `RMC` sentence reported status `'A'` (active). */
    bool rmc_active_ = false;
    /** @brief Relaxed atomic count of total decoded NMEA sentences. */
    castle::atomic<uint32_t> sentences_{0U};
    /** @brief Relaxed atomic count of checksum-present verified NMEA sentences. */
    castle::atomic<uint32_t> verified_{0U};
    /** @brief Relaxed atomic count of NMEA parser errors. */
    castle::atomic<uint32_t> errors_{0U};
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_NMEA_STREAM_HPP
