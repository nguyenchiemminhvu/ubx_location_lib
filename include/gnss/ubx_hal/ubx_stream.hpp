/**
 * @file ubx_stream.hpp
 * @brief UBX parser + decoder registry of one receiver port, publishing into the data store.
 *
 * Runs entirely on the port's receiver thread (feed() is called by port_receiver). Decoded
 * messages become data-store values: NAV-PVT -> location, NAV-SAT -> satellites, NAV-DOP -> dop,
 * TIM-TP / NAV-TIMEGPS / NAV-STATUS / NAV-TIMEUTC / NAV-CLOCK -> timing, NAV-ATT -> attitude,
 * ESF-INS / ESF-STATUS -> dead_reckoning, ESF-MEAS -> dead_reckoning_input,
 * RXM-MEASX -> raw_measurements, RXM-TM -> rxm_tm, MON-IO / MON-TXBUF / MON-SPAN -> monitor, SEC-SIG -> security,
 * MON-VER -> receiver_info, CFG-VALGET -> datum_info (when NAVSPG-USRDAT keys are present).
 * On the control port, ACK/NAK and CFG-VALGET responses are forwarded to the ubx_controller.
 * Positions pass through the china_service before publication.
 *
 * The class is templated on the port index only so that each port is a distinct object-graph
 * type; the implementation is explicitly instantiated for every port in ubx_stream.cpp.
 */
#ifndef GNSS_HAL_UBX_STREAM_HPP
#define GNSS_HAL_UBX_STREAM_HPP

#include "gnss/core/component.hpp"
#include "gnss/data/store.hpp"
#include "gnss/ubx_hal/ubx_controller.hpp"
#include "gnss/service/china_service.hpp"

#include "castle/core/status.hpp"
#include "castle/sync/atomic.hpp"
#include "castle_ext/parsers/ubx_parser/decoder_registry.hpp"
#include "castle_ext/parsers/ubx_parser/ubx_parser.hpp"

#include <stdint.h>

namespace gnss
{
namespace hal
{

namespace ubx_decoders
{

namespace up = castle::parsers::ubx_parser;

/** @brief Decoder for `UBX-NAV-PVT` (`0x01 0x07`) navigation position/velocity/time solutions. */
using nav_pvt = up::nav_pvt_decoder<>;
/** @brief Decoder for `UBX-NAV-SAT` (`0x01 0x35`) satellite sky-view status. */
using nav_sat = up::nav_sat_decoder<>;
/** @brief Decoder for `UBX-NAV-DOP` (`0x01 0x04`) dilution of precision values. */
using nav_dop = up::nav_dop_decoder<>;
/** @brief Decoder for `UBX-TIM-TP` (`0x0D 0x01`) time-pulse timing data. */
using tim_tp = up::tim_tp_decoder<>;
/** @brief Decoder for `UBX-NAV-TIMEGPS` (`0x01 0x20`) GPS time solution. */
using nav_timegps = up::nav_timegps_decoder<>;
/** @brief Decoder for `UBX-NAV-STATUS` (`0x01 0x03`) receiver navigation status and TTFF. */
using nav_status = up::nav_status_decoder<>;
/** @brief Decoder for `UBX-NAV-TIMEUTC` (`0x01 0x21`) UTC time solution. */
using nav_timeutc = up::nav_timeutc_decoder<>;
/** @brief Decoder for `UBX-NAV-CLOCK` (`0x01 0x22`) receiver clock bias and drift. */
using nav_clock = up::nav_clock_decoder<>;
/** @brief Decoder for `UBX-NAV-ATT` (`0x01 0x05`) vehicle attitude angles. */
using nav_att = up::nav_att_decoder<>;
/** @brief Decoder for `UBX-ESF-INS` (`0x10 0x15`) compensated IMU angular rates and accelerations. */
using esf_ins = up::esf_ins_decoder<>;
/** @brief Decoder for `UBX-ESF-STATUS` (`0x10 0x10`) external sensor fusion calibration/fault status. */
using esf_status = up::esf_status_decoder<>;
/** @brief Decoder for `UBX-ESF-MEAS` (`0x10 0x02`) external sensor measurement batches. */
using esf_meas = up::esf_meas_decoder<>;
/** @brief Decoder for `UBX-RXM-MEASX` (`0x02 0x14`) raw satellite code-phase/Doppler measurements. */
using rxm_measx = up::rxm_measx_decoder<>;
/** @brief Decoder for `UBX-RXM-TM` (`0x02 0x74`, including `SEC-CRC` `0x27 0x0B` encapsulated frames). */
using rxm_tm = up::rxm_tm_decoder<>;
/** @brief Decoder for `UBX-MON-IO` (`0x0A 0x02`) receiver I/O port byte and error counters. */
using mon_io = up::mon_io_decoder<>;
/** @brief Decoder for `UBX-MON-TXBUF` (`0x0A 0x08`) transmitter buffer occupancy statistics. */
using mon_txbuf = up::mon_txbuf_decoder<>;
/** @brief Decoder for `UBX-MON-SPAN` (`0x0A 0x31`) RF spectrum analyzer summaries. */
using mon_span = up::mon_span_decoder<>;
/** @brief Decoder for `UBX-SEC-SIG` (`0x27 0x09`) jamming and spoofing security indicators. */
using sec_sig = up::sec_sig_decoder<>;
/** @brief Decoder for `UBX-ACK-ACK` (`0x05 0x01`) command acceptance frames. */
using ack_ack = up::ack_ack_decoder<>;
/** @brief Decoder for `UBX-ACK-NAK` (`0x05 0x00`) command rejection frames. */
using ack_nak = up::ack_nak_decoder<>;
/** @brief Decoder for `UBX-CFG-VALGET` (`0x06 0x8B`) configuration key readback responses. */
using cfg_valget = up::cfg_valget_decoder<>;
/** @brief Decoder for `UBX-MON-VER` (`0x0A 0x04`) receiver firmware/hardware/protocol identification. */
using mon_ver = up::mon_ver_decoder<>;
/** @brief Decoder for `UBX-INF-*` (`0x04 *`) ASCII diagnostic messages from the receiver. */
using inf = up::inf_decoder<>;

/** @brief Messages consumed by the service. Adding one is a line here plus a handler. */
using registry = up::decoder_registry<
    nav_pvt,
    nav_sat,
    nav_dop,
    tim_tp,
    nav_timegps,
    nav_status,
    nav_timeutc,
    nav_clock,
    nav_att,
    esf_ins,
    esf_status,
    esf_meas,
    rxm_measx,
    rxm_tm,
    mon_io,
    mon_txbuf,
    mon_span,
    sec_sig,
    ack_ack,
    ack_nak,
    cfg_valget,
    mon_ver,
    inf>;
} // namespace ubx_decoders

/**
 * @brief Per-UART-port UBX framing parser and 23-message decoder pipeline publishing to `data::store`.
 *
 * Instantiated statically per port (`ubx_stream<0U>`, `ubx_stream<1U>`) and driven exclusively on
 * `port_receiver<Port>`'s worker thread without parser locks. Applies `service::china_service`
 * before publishing `data::location` and forwards control-plane responses on `control_port` (`0U`).
 *
 * @tparam Port Logical host UART port index (`0 .. max_ports - 1`).
 */
template <port_index Port>
class ubx_stream final : public core::component<ubx_stream<Port>>
{
    static_assert(Port < max_ports, "port index out of range");

public:
    /** @brief Fits large periodic frames such as UBX-MON-SPAN (4280 B on multi-band receivers). */
    static constexpr castle::size_type max_payload = static_cast<castle::size_type>(GNSS_CFG_UBX_MAX_PAYLOAD);

    /**
     * @brief Constructs the port-scoped UBX stream bound to `store`, `china`, and `controller`.
     *
     * @param store Central data store receiving decoded per-port and global records.
     * @param china Geodetic datum transformer applied to `NAV-PVT` positions before publication.
     * @param controller Control-plane endpoint receiving `ACK`/`NAK` and `CFG-VALGET` on `control_port`.
     */
    ubx_stream(data::store& store, service::china_service& china, ubx_controller& controller) noexcept;

    /**
     * @brief Connects all 23 message decoders to `registry_`, attaches `parser_`, and activates lifecycle.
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
     * @brief Feeds a contiguous chunk of raw port bytes through the Fletcher-16 UBX parser (`port_receiver<Port>` thread).
     *
     * Synchronously invokes bound `on_*` handlers for every complete valid UBX frame found in `data`.
     *
     * @param data Pointer to raw bytes read from UART or `.rec` replay file.
     * @param size Number of bytes in `data`.
     */
    void feed(const uint8_t* data, castle::size_type size) noexcept;

    /**
     * @brief Resets partial frame state and multi-message merge buffers (`timing_`, `dead_reckoning_`, `monitor_`).
     *
     * Invoked by `port_receiver<Port>` on every port `(re)open`, baud-rate switch, or replay loop rewind.
     */
    void restart() noexcept;

    /**
     * @brief Returns the cumulative count of Fletcher-16 verified UBX frames decoded on `Port` (thread-safe).
     *
     * @return Relaxed atomic frame count.
     */
    uint32_t frames() const noexcept;

    /**
     * @brief Returns the cumulative count of UBX checksum/length parse errors on `Port` (thread-safe).
     *
     * @return Relaxed atomic error count.
     */
    uint32_t errors() const noexcept;

private:
    /** @brief Converts `UBX-NAV-PVT` into `data::location` (with GCJ-02 shift) and fallback UTC `timing_`. */
    void on_nav_pvt(const castle::protocols::ubx::messages::nav_pvt& message) noexcept;
    /** @brief Converts `UBX-NAV-SAT` into `data::satellites` and publishes to `Port`. */
    void on_nav_sat(const castle::protocols::ubx::messages::nav_sat<>& message) noexcept;
    /** @brief Converts `UBX-NAV-DOP` into `data::dop` and publishes to `Port`. */
    void on_nav_dop(const castle::protocols::ubx::messages::nav_dop& message) noexcept;
    /** @brief Merges `UBX-TIM-TP` time-pulse fields into `timing_` and publishes to `Port`. */
    void on_tim_tp(const castle::protocols::ubx::messages::tim_tp& message) noexcept;
    /** @brief Merges `UBX-NAV-TIMEGPS` GPS week/TOW/leap-seconds into `timing_` and publishes to `Port`. */
    void on_nav_timegps(const castle::protocols::ubx::messages::nav_timegps& message) noexcept;
    /** @brief Merges `UBX-NAV-STATUS` TTFF and startup elapsed time into `timing_` and publishes to `Port`. */
    void on_nav_status(const castle::protocols::ubx::messages::nav_status& message) noexcept;
    /** @brief Merges `UBX-NAV-TIMEUTC` UTC fields into `timing_` and publishes to `Port`. */
    void on_nav_timeutc(const castle::protocols::ubx::messages::nav_timeutc& message) noexcept;
    /** @brief Merges `UBX-NAV-CLOCK` bias/drift/accuracy fields into `timing_` and publishes to `Port`. */
    void on_nav_clock(const castle::protocols::ubx::messages::nav_clock& message) noexcept;
    /** @brief Converts `UBX-NAV-ATT` into `data::attitude` and publishes to `Port`. */
    void on_nav_att(const castle::protocols::ubx::messages::nav_att& message) noexcept;
    /** @brief Merges `UBX-ESF-INS` compensated IMU dynamics into `dead_reckoning_` and publishes to `Port`. */
    void on_esf_ins(const castle::protocols::ubx::messages::esf_ins& message) noexcept;
    /** @brief Merges `UBX-ESF-STATUS` fusion mode and sensor health into `dead_reckoning_` and publishes to `Port`. */
    void on_esf_status(const castle::protocols::ubx::messages::esf_status<>& message) noexcept;
    /** @brief Converts `UBX-ESF-MEAS` sensor inputs into `data::dead_reckoning_input` and publishes to `Port`. */
    void on_esf_meas(const castle::protocols::ubx::messages::esf_meas<>& message) noexcept;
    /** @brief Converts `UBX-RXM-MEASX` satellite observables into `data::raw_measurements` and publishes to `Port`. */
    void on_rxm_measx(const castle::protocols::ubx::messages::rxm_measx<>& message) noexcept;
    /** @brief Converts `UBX-RXM-TM` (direct or `SEC-CRC` unwrapped) into `data::rxm_tm` and publishes to `Port`. */
    void on_rxm_tm(const castle::protocols::ubx::messages::rxm_tm<>& message) noexcept;
    /** @brief Merges `UBX-MON-IO` port counters into `monitor_` and publishes to `Port`. */
    void on_mon_io(const castle::protocols::ubx::messages::mon_io<>& message) noexcept;
    /** @brief Merges `UBX-MON-TXBUF` buffer occupancy into `monitor_` and publishes to `Port`. */
    void on_mon_txbuf(const castle::protocols::ubx::messages::mon_txbuf& message) noexcept;
    /** @brief Merges `UBX-MON-SPAN` RF block summaries into `monitor_` and publishes to `Port`. */
    void on_mon_span(const castle::protocols::ubx::messages::mon_span<>& message) noexcept;
    /** @brief Converts `UBX-SEC-SIG` jamming/spoofing status into `data::security` and publishes to `Port`. */
    void on_sec_sig(const castle::protocols::ubx::messages::sec_sig& message) noexcept;
    /** @brief Inspects `UBX-CFG-VALGET` for `CFG-NAVSPG-USRDAT*` keys and publishes global `data::datum_info`. */
    void on_cfg_valget(const castle::protocols::ubx::messages::cfg_valget<>& message) noexcept;
    /** @brief Converts `UBX-MON-VER` into global `data::receiver_info`, logs versions, and publishes. */
    void on_mon_ver(const castle::protocols::ubx::messages::mon_ver<>& message) noexcept;
    /** @brief Logs ASCII `UBX-INF-*` diagnostic strings at matching `gnss::log` severities. */
    void on_inf(const castle::protocols::ubx::messages::inf<>& message) noexcept;
    /** @brief Updates `timing_.valid` and publishes `timing_` onto `Port`. */
    void publish_timing() noexcept;
    /** @brief Updates `dead_reckoning_.valid` and publishes `dead_reckoning_` onto `Port`. */
    void publish_dead_reckoning() noexcept;
    /** @brief Updates `monitor_.valid` and publishes `monitor_` onto `Port`. */
    void publish_monitor() noexcept;

    /** @brief Central data store receiving published records. */
    data::store& store_;
    /** @brief Mainland China WGS-84 -> GCJ-02 transformer. */
    service::china_service& china_;
    /** @brief Receiver UBX control plane notified on `control_port`. */
    ubx_controller& controller_;

    /** @brief Stateful byte-by-byte UBX sync/length/Fletcher-16 framing parser. */
    castle::parsers::ubx_parser::ubx_parser<max_payload> parser_{};
    /** @brief Compile-time registry of all 23 typed UBX message decoders. */
    ubx_decoders::registry registry_{};
    /** @brief Callback connection for `UBX-NAV-PVT`. */
    ubx_decoders::nav_pvt::connection_type pvt_connection_{};
    /** @brief Callback connection for `UBX-NAV-SAT`. */
    ubx_decoders::nav_sat::connection_type sat_connection_{};
    /** @brief Callback connection for `UBX-NAV-DOP`. */
    ubx_decoders::nav_dop::connection_type dop_connection_{};
    /** @brief Callback connection for `UBX-TIM-TP`. */
    ubx_decoders::tim_tp::connection_type tim_tp_connection_{};
    /** @brief Callback connection for `UBX-NAV-TIMEGPS`. */
    ubx_decoders::nav_timegps::connection_type timegps_connection_{};
    /** @brief Callback connection for `UBX-NAV-STATUS`. */
    ubx_decoders::nav_status::connection_type status_connection_{};
    /** @brief Callback connection for `UBX-NAV-TIMEUTC`. */
    ubx_decoders::nav_timeutc::connection_type timeutc_connection_{};
    /** @brief Callback connection for `UBX-NAV-CLOCK`. */
    ubx_decoders::nav_clock::connection_type clock_connection_{};
    /** @brief Callback connection for `UBX-NAV-ATT`. */
    ubx_decoders::nav_att::connection_type att_connection_{};
    /** @brief Callback connection for `UBX-ESF-INS`. */
    ubx_decoders::esf_ins::connection_type esf_ins_connection_{};
    /** @brief Callback connection for `UBX-ESF-STATUS`. */
    ubx_decoders::esf_status::connection_type esf_status_connection_{};
    /** @brief Callback connection for `UBX-ESF-MEAS`. */
    ubx_decoders::esf_meas::connection_type esf_meas_connection_{};
    /** @brief Callback connection for `UBX-RXM-MEASX`. */
    ubx_decoders::rxm_measx::connection_type rxm_measx_connection_{};
    /** @brief Callback connection for `UBX-RXM-TM`. */
    ubx_decoders::rxm_tm::connection_type rxm_tm_connection_{};
    /** @brief Callback connection for `UBX-MON-IO`. */
    ubx_decoders::mon_io::connection_type mon_io_connection_{};
    /** @brief Callback connection for `UBX-MON-TXBUF`. */
    ubx_decoders::mon_txbuf::connection_type mon_txbuf_connection_{};
    /** @brief Callback connection for `UBX-MON-SPAN`. */
    ubx_decoders::mon_span::connection_type mon_span_connection_{};
    /** @brief Callback connection for `UBX-SEC-SIG`. */
    ubx_decoders::sec_sig::connection_type sec_sig_connection_{};
    /** @brief Callback connection for `UBX-ACK-ACK` (bound on `control_port` only). */
    ubx_decoders::ack_ack::connection_type ack_connection_{};
    /** @brief Callback connection for `UBX-ACK-NAK` (bound on `control_port` only). */
    ubx_decoders::ack_nak::connection_type nak_connection_{};
    /** @brief Callback connection for `UBX-CFG-VALGET` (bound on `control_port` only). */
    ubx_decoders::cfg_valget::connection_type valget_connection_{};
    /** @brief Callback connection for `UBX-MON-VER`. */
    ubx_decoders::mon_ver::connection_type mon_ver_connection_{};
    /** @brief Callback connection for `UBX-INF-*`. */
    ubx_decoders::inf::connection_type inf_connection_{};

    // Receiver-thread merged state for multi-message buffers.
    /** @brief Per-port accumulator merging `TIM-TP`, `NAV-TIMEGPS`, `NAV-STATUS`, `NAV-TIMEUTC`, and `NAV-CLOCK`. */
    data::timing timing_{};
    /** @brief Per-port accumulator merging `ESF-INS` and `ESF-STATUS`. */
    data::dead_reckoning dead_reckoning_{};
    /** @brief Per-port accumulator merging `MON-IO`, `MON-TXBUF`, and `MON-SPAN`. */
    data::monitor monitor_{};
    /** @brief Accumulator merging `CFG-NAVSPG-USRDAT*` readback keys into `data::datum_info`. */
    data::datum_info datum_{};
    /** @brief True once `CFG-NAVSPG-USRDAT_MAJA` has been observed in `datum_`. */
    bool datum_maja_seen_ = false;
    /** @brief True once `CFG-NAVSPG-USRDAT_FLAT` has been observed in `datum_`. */
    bool datum_flat_seen_ = false;
    /** @brief Relaxed atomic count of decoded valid UBX frames. */
    castle::atomic<uint32_t> frames_{0U};
    /** @brief Relaxed atomic count of UBX parser framing/checksum errors. */
    castle::atomic<uint32_t> errors_{0U};
};

} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_UBX_STREAM_HPP
