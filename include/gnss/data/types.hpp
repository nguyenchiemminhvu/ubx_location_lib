/**
 * @file types.hpp
 * @brief Value types published in the central data store.
 *
 * Producers fill one value and publish it; consumers read zero-copy snapshots. Physical fields
 * use Castle units so the unit travels with the value. Every type is trivially copyable apart
 * from fixed-capacity Castle containers, so publishing is one bounded copy.
 */
#ifndef GNSS_DATA_TYPES_HPP
#define GNSS_DATA_TYPES_HPP

#include "gnss/common/types.hpp"

#include "castle/dsa/array.hpp"
#include "castle/dsa/string.hpp"
#include "castle/dsa/vector.hpp"
#include "castle/math/ratio.hpp"
#include "castle/units/acceleration.hpp"
#include "castle/units/angle.hpp"
#include "castle/units/angular_velocity.hpp"
#include "castle/units/distance.hpp"
#include "castle/units/frequency.hpp"
#include "castle/units/gain.hpp"
#include "castle/units/geo.hpp"
#include "castle/units/time.hpp"
#include "castle/units/velocity.hpp"

#include <stdint.h>

namespace gnss
{
namespace data
{

/** @brief Double-precision angle in degrees (`castle::units::degrees<double>`). */
using degrees = castle::units::degrees<double>;
/** @brief Geodetic latitude or longitude angle in degrees (`castle::units::geo_degrees<double>`). */
using geo_degrees = castle::units::geo_degrees<double>;
/** @brief Signed 8-bit satellite elevation angle in degrees (`[-90..90 deg]`). */
using elevation_degrees = castle::units::degrees<int8_t>;
/** @brief Signed 16-bit satellite azimuth angle in degrees (`[0..360 deg]`). */
using azimuth_degrees = castle::units::degrees<int16_t>;

/** @brief Double-precision linear distance in meters. */
using meters = castle::units::meters<double>;
/** @brief Double-precision linear distance/altitude/accuracy in millimeters. */
using millimeters = castle::units::millimeters<double>;
/** @brief Signed 16-bit distance in decimeters (`0.1 m`), matching UBX `NAV-SAT` pseudorange residuals. */
using decimeters_i16 =
    castle::units::quantity<castle::units::scaled_unit_t<castle::units::meter_unit, castle::units::deci>, int16_t>;

/** @brief Double-precision linear speed in meters per second (`m/s`). */
using meters_per_second = castle::units::meters_per_second<double>;
/** @brief Double-precision linear velocity or speed accuracy in millimeters per second (`mm/s`). */
using millimeters_per_second = castle::units::millimeters_per_second<double>;
/** @brief Double-precision nautical speed over ground in knots (`kn`). */
using knots = castle::units::knots<double>;
/** @brief Double-precision ground speed in kilometers per hour (`km/h`). */
using kilometers_per_hour = castle::units::kilometers_per_hour<double>;

/** @brief Double-precision specific force / linear acceleration in `m/s^2`. */
using meters_per_second_squared = castle::units::meters_per_second_squared<double>;
/** @brief Double-precision angular velocity in degrees per second (`deg/s`). */
using degrees_per_second = castle::units::degrees_per_second<double>;

/** @brief Double-precision frequency in Hertz (`Hz`). */
using hertz = castle::units::hertz<double>;
/** @brief Unsigned 32-bit frequency in Hertz (`Hz`), used for RF spectrum spans and center frequencies. */
using hertz_u32 = castle::units::hertz<uint32_t>;
/** @brief Unsigned 8-bit frequency in Hertz (`Hz`), used for ESF sensor observation rates. */
using hertz_u8 = castle::units::hertz<uint8_t>;
/** @brief Unsigned 8-bit logarithmic gain in decibels (`dB`), used for RF PGA gain. */
using decibels_u8 = castle::units::decibels<uint8_t>;

/** @brief Kind tag separating carrier-to-noise density [dBHz] from pure gain [dB]. */
struct cno_kind
{
};

/** @brief Dimensionless Castle unit tagged with `cno_kind` representing `1 dBHz`. */
using decibel_hertz_unit =
    castle::units::unit<castle::units::dim::dimensionless, castle::math::ratio<1>, 0, castle::math::ratio<0>, cno_kind>;
/** @brief Unsigned 8-bit carrier-to-noise density ratio quantity in `dBHz`. */
using decibel_hertz = castle::units::quantity<decibel_hertz_unit, uint8_t>;

/** @brief Unsigned 32-bit GNSS time-of-week duration in milliseconds (`[0..604799999 ms]`). */
using tow_milliseconds = castle::units::milliseconds<uint32_t>;
/** @brief Double-precision fractional millisecond duration (code phase and TOW accuracies). */
using fractional_milliseconds = castle::units::milliseconds<double>;
/** @brief Unsigned 8-bit integer millisecond quantity (integer code-phase part). */
using milliseconds_u8 = castle::units::milliseconds<uint8_t>;
/** @brief Signed 32-bit microsecond sub-second offset. */
using microseconds_i32 = castle::units::microseconds<int32_t>;
/** @brief Signed 32-bit nanosecond sub-second offset or receiver clock bias. */
using nanoseconds_i32 = castle::units::nanoseconds<int32_t>;
/** @brief Unsigned 32-bit nanosecond time accuracy estimate. */
using nanoseconds_u32 = castle::units::nanoseconds<uint32_t>;
/** @brief Signed 32-bit picosecond time-pulse quantization error. */
using picoseconds_i32 = castle::chrono::duration<int32_t, castle::units::pico>;
/** @brief Signed 8-bit leap-second offset (`GPS - UTC` in whole seconds). */
using seconds_i8 = castle::units::seconds<int8_t>;
/** @brief Unsigned 32-bit picosecond sub-millisecond time-mark fraction. */
using picoseconds_u32 = castle::chrono::duration<uint32_t, castle::units::pico>;
/** @brief Unsigned 16-bit GNSS week number quantity. */
using weeks_u16 = castle::units::weeks<uint16_t>;

/** @brief Kind tag for fractional clock drift / frequency accuracy (time per time). */
struct clock_drift_kind
{
};

/** @brief Dimensionless unit scaled by `10^-9` (`clock_drift_kind`) representing `1 ns/s`. */
using nanosecond_per_second_unit = castle::units::unit<castle::units::dim::dimensionless,
                                                       castle::units::nano,
                                                       0,
                                                       castle::math::ratio<0>,
                                                       clock_drift_kind>;
/** @brief Dimensionless unit scaled by `10^-12` (`clock_drift_kind`) representing `1 ps/s`. */
using picosecond_per_second_unit = castle::units::unit<castle::units::dim::dimensionless,
                                                       castle::units::pico,
                                                       0,
                                                       castle::math::ratio<0>,
                                                       clock_drift_kind>;
/** @brief Signed 32-bit receiver clock drift rate in nanoseconds per second (`ns/s`). */
using nanoseconds_per_second = castle::units::quantity<nanosecond_per_second_unit, int32_t>;
/** @brief Unsigned 32-bit receiver oscillator frequency accuracy in picoseconds per second (`ps/s`). */
using picoseconds_per_second = castle::units::quantity<picosecond_per_second_unit, uint32_t>;

/**
 * @brief Navigation fix classification decoded from `UBX-NAV-PVT` (`fixType`).
 */
enum class fix_type : uint8_t
{
    /** @brief No valid position or time fix. */
    none = 0U,
    /** @brief Dead-reckoning only solution (external IMU/wheel sensors without GNSS). */
    dead_reckoning = 1U,
    /** @brief 2-D GNSS fix (horizontal position only, altitude constrained/held). */
    fix_2d = 2U,
    /** @brief Full 3-D GNSS fix. */
    fix_3d = 3U,
    /** @brief Combined GNSS + dead-reckoning sensor-fusion solution. */
    gnss_dead_reckoning = 4U,
    /** @brief Surveyed/static time-only fix. */
    time_only = 5U
};

/**
 * @brief Converts a `fix_type` enumerator to a compact log token (`"NONE"`, `"DR"`, `"2D"`, `"3D"`, `"GNSS+DR"`, `"TIME"`).
 *
 * @param value Fix type to stringify.
 * @return Static null-terminated string representation of `value`.
 */
inline const char* to_string(fix_type value) noexcept
{
    switch (value)
    {
        case fix_type::dead_reckoning: { return "DR"; }
        case fix_type::fix_2d: { return "2D"; }
        case fix_type::fix_3d: { return "3D"; }
        case fix_type::gnss_dead_reckoning: { return "GNSS+DR"; }
        case fix_type::time_only: { return "TIME"; }
        case fix_type::none: { break; }
    }
    return "NONE";
}

/** @brief Coordinate datum of the consumer-facing position. */
enum class datum : uint8_t
{
    /** @brief Unshifted World Geodetic System 1984 coordinates as output by the receiver. */
    wgs84 = 0U,
    gcj02 = 1U   /**< Shifted for mainland China by the china_service. */
};

/**
 * @brief Converts a `datum` enumerator into `"WGS-84"` or `"GCJ-02"`.
 *
 * @param value Coordinate datum to format.
 * @return Static null-terminated datum name.
 */
inline const char* to_string(datum value) noexcept
{
    return (value == datum::gcj02) ? "GCJ-02" : "WGS-84";
}

/**
 * @brief Geodetic horizontal coordinates (latitude positive North, longitude positive East).
 */
struct geo_position
{
    /** @brief Geodetic latitude in degrees (`[-90..+90]`). */
    geo_degrees latitude{0.0};
    /** @brief Geodetic longitude in degrees (`[-180..+180]`). */
    geo_degrees longitude{0.0};
};

/** @brief UTC date and time as reported by the receiver. */
struct utc_timestamp
{
    /** @brief Four-digit proleptic Gregorian year (e.g. `2026`), or `0` if unknown. */
    uint16_t year = 0U;
    /** @brief Calendar month (`1..12`), or `0` if unknown. */
    uint8_t month = 0U;
    /** @brief Day of month (`1..31`), or `0` if unknown. */
    uint8_t day = 0U;
    /** @brief UTC hour of day (`0..23`). */
    uint8_t hour = 0U;
    /** @brief UTC minute of hour (`0..59`). */
    uint8_t minute = 0U;
    /** @brief UTC second of minute (`0..60`, allowing leap second). */
    uint8_t second = 0U;
    /** @brief Millisecond within the current UTC second (`0..999`). */
    uint16_t millisecond = 0U;
    /** @brief Raw UBX validity bitmask (`validDate`, `validTime`, `fullyResolved`, `validMag`). */
    uint8_t validity_flags = 0U;
    /** @brief True when the receiver confirms the UTC calendar date is valid. */
    bool date_valid = false;
    /** @brief True when the receiver confirms the UTC time-of-day is valid. */
    bool time_valid = false;
    /** @brief True when UTC time of day has no leap-second uncertainty (`fullyResolved`). */
    bool fully_resolved = false;
};

/**
 * @brief Consumer-facing position/velocity/time solution (from UBX-NAV-PVT).
 *
 * Units match u-blox receiver output (millimeters for altitudes/accuracies, mm/s for velocities
 * and speed accuracy, degrees for positions/headings). `position` is already GCJ-02 inside
 * mainland China; `wgs84` keeps the raw receiver solution for geodesic computations.
 */
struct location
{
    /** @brief Logical host UART port index (`0` or `1`) that produced this PVT epoch. */
    port_index source_port = control_port;
    milliseconds received_at{0};                 /**< Monotonic reception time [ms]. */
    tow_milliseconds gps_time_of_week{0U};       /**< GPS time of week iTOW [ms]. */
    milliseconds utc_timestamp_ms{0};            /**< UTC Unix timestamp [ms]. */
    tow_milliseconds subsecond_ms{0U};           /**< iTOW % 1000 [ms]. */
    microseconds_i32 subsecond_us{0};            /**< nano / 1000 [us]. */
    nanoseconds_i32 nanosecond{0};               /**< Sub-second fraction [-1e9..1e9 ns]. */
    /** @brief Broken-down UTC calendar date/time and receiver validity flags. */
    utc_timestamp utc{};

    /** @brief Receiver navigation fix mode (`none`, `dead_reckoning`, `fix_2d`, `fix_3d`, `gnss_dead_reckoning`, `time_only`). */
    fix_type fix = fix_type::none;
    /** @brief Number of space vehicles used in the navigation solution (`numSV`). */
    uint8_t satellites_used = 0U;
    uint8_t flags = 0U;                          /**< Raw UBX-NAV-PVT fix-status flags. */
    uint8_t flags2 = 0U;                         /**< Raw UBX-NAV-PVT additional flags2. */
    uint8_t flags3 = 0U;                         /**< Raw UBX-NAV-PVT additional flags3. */
    /** @brief True when position and velocity are within DOP and accuracy masks (`gnssFixOK`). */
    bool fix_ok = false;
    /** @brief True when DGPS, SBAS, or RTK differential corrections were applied (`diffSoln`). */
    bool differential = false;
    /** @brief True when `vehicle_heading` is valid (fused IMU/vehicle attitude active). */
    bool vehicle_heading_valid = false;
    /** @brief True when `magnetic_declination` and `magnetic_declination_accuracy` are valid. */
    bool magnetic_declination_valid = false;
    bool valid = false;                          /**< fix_ok, 2D/3D/GNSS+DR and lat/lon valid. */

    /** @brief Datum of `position` (`datum::gcj02` inside mainland China when shift is enabled, else `datum::wgs84`). */
    datum coordinate_datum = datum::wgs84;
    /** @brief Consumer-facing horizontal position (datum-shifted to GCJ-02 when applicable). */
    geo_position position{};
    /** @brief Unmodified raw WGS-84 horizontal position retained for geodesic distance calculations. */
    geo_position wgs84{};
    millimeters altitude_ellipsoid{0.0};         /**< Height above ellipsoid [mm]. */
    millimeters altitude_msl{0.0};               /**< Height above MSL [mm]. */

    millimeters horizontal_accuracy{0.0};        /**< Horizontal accuracy [mm]. */
    millimeters vertical_accuracy{0.0};          /**< Vertical accuracy [mm]. */
    millimeters_per_second speed_accuracy{0.0};  /**< Speed accuracy [mm/s]. */
    degrees heading_accuracy{0.0};               /**< Heading accuracy [deg]. */
    nanoseconds_u32 time_accuracy{0U};           /**< UTC time accuracy [ns]. */
    degrees magnetic_declination_accuracy{0.0};  /**< Magnetic declination accuracy [deg]. */

    millimeters_per_second velocity_north{0.0};  /**< NED north velocity [mm/s]. */
    millimeters_per_second velocity_east{0.0};   /**< NED east velocity [mm/s]. */
    millimeters_per_second velocity_down{0.0};   /**< NED down velocity [mm/s]. */
    millimeters_per_second ground_speed{0.0};    /**< 2-D ground speed [mm/s]. */

    degrees vehicle_heading{0.0};                /**< Vehicle heading [deg]. */
    degrees heading_of_motion{0.0};              /**< Motion heading [deg]. */
    degrees magnetic_declination{0.0};           /**< Magnetic declination [deg]. */
    /** @brief Position (3-D) dilution of precision (`pDOP`, dimensionless). */
    double position_dop = 0.0;
};

/** @brief Maximum number of satellites stored in per-epoch `satellites` and `nmea_data` vectors. */
static constexpr castle::size_type max_satellites = 64U;

/** @brief Per-satellite record populated from UBX-NAV-SAT. */
struct satellite
{
    uint8_t gnss_id = 0U;                        /**< 0=GPS 1=SBAS 2=Galileo 3=BeiDou 5=QZSS 6=GLONASS. */
    /** @brief Space vehicle identifier within the constellation (`svId`). */
    uint8_t sv_id = 0U;
    decibel_hertz cno{0U};                       /**< Carrier-to-noise density [dBHz]. */
    elevation_degrees elevation{0};              /**< Elevation angle [-90..90 deg]. */
    azimuth_degrees azimuth{0};                  /**< Azimuth angle [0..360 deg]. */
    decimeters_i16 pseudorange_residual{0};      /**< Pseudorange residual [0.1 m]. */
    /** @brief True when this satellite is actively used in the navigation fix. */
    bool used = false;
    /** @brief True when almanac data is available for this satellite. */
    bool has_almanac = false;
    /** @brief True when ephemeris data is available for this satellite. */
    bool has_ephemeris = false;
    /** @brief True when satellite signal health is reported healthy. */
    bool healthy = false;
    /** @brief True when any differential correction is available/applied for this SV. */
    bool diff_correction = false;
    /** @brief True when SBAS corrections are applied for this SV. */
    bool sbas_correction = false;
    /** @brief True when RTCM corrections are applied for this SV. */
    bool rtcm_correction = false;
};

/** @brief Satellite sky-view table populated from UBX-NAV-SAT. */
struct satellites
{
    /** @brief Logical host UART port index that decoded this `UBX-NAV-SAT` frame. */
    port_index source_port = control_port;
    /** @brief Monotonic timestamp when this message was decoded [ms]. */
    milliseconds received_at{0};
    /** @brief Navigation epoch GPS time of week (`iTOW`) [ms]. */
    tow_milliseconds gps_time_of_week{0U};
    uint8_t reported = 0U;                       /**< Count on the wire; may exceed stored capacity. */
    /** @brief Count of stored satellites marked `used == true`. */
    uint8_t used = 0U;
    /** @brief True once populated from a valid `UBX-NAV-SAT` frame. */
    bool valid = false;
    /** @brief Fixed-capacity list of up to `max_satellites` decoded satellite records. */
    castle::dsa::vector<satellite, max_satellites> list{};
};

/** @brief Dilution of precision values populated from UBX-NAV-DOP. */
struct dop
{
    /** @brief Logical host UART port index that decoded this `UBX-NAV-DOP` frame. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp [ms]. */
    milliseconds received_at{0};
    /** @brief Navigation epoch GPS time of week (`iTOW`) [ms]. */
    tow_milliseconds gps_time_of_week{0U};
    /** @brief Geometric dilution of precision. */
    double gdop = 0.0;
    /** @brief Position (3-D) dilution of precision. */
    double pdop = 0.0;
    /** @brief Time dilution of precision. */
    double tdop = 0.0;
    /** @brief Vertical dilution of precision. */
    double vdop = 0.0;
    /** @brief Horizontal dilution of precision. */
    double hdop = 0.0;
    /** @brief Northing dilution of precision. */
    double ndop = 0.0;
    /** @brief Easting dilution of precision. */
    double edop = 0.0;
    /** @brief True once populated from a valid `UBX-NAV-DOP` frame. */
    bool valid = false;
};

/**
 * @brief Aggregated receiver timing solution (UBX-TIM-TP, UBX-NAV-TIMEGPS, UBX-NAV-STATUS,
 *        UBX-NAV-TIMEUTC, and UBX-NAV-CLOCK).
 */
struct timing
{
    /** @brief Logical host UART port index maintaining this merged timing state. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp of the most recent contributing timing message [ms]. */
    milliseconds received_at{0};

    // UBX-TIM-TP
    milliseconds tp_tow{0};                      /**< Time-pulse TOW [ms]. */
    uint32_t tp_sub_ms = 0U;                     /**< Sub-ms part [2^-32 ms]. */
    picoseconds_i32 tp_quantization_error{0};    /**< Quantization error [ps]. */
    /** @brief Time-pulse week number (`UBX-TIM-TP`). */
    uint16_t tp_week = 0U;
    uint8_t tp_time_base = 0U;                   /**< 0=GNSS, 1=UTC. */
    /** @brief GNSS reference time source ID when `tp_time_base == 0`. */
    uint8_t tp_time_ref_gnss = 0U;
    /** @brief UTC standard identifier (`UBX-TIM-TP`). */
    uint8_t tp_utc_standard = 0U;
    /** @brief True when UTC information is available for the next time pulse. */
    bool tp_utc_available = false;
    /** @brief True when `tp_quantization_error` is valid. */
    bool tp_q_err_valid = false;
    /** @brief True once at least one `UBX-TIM-TP` frame has been merged. */
    bool tp_valid = false;

    // UBX-NAV-TIMEGPS
    tow_milliseconds gps_tow{0U};                /**< GPS time of week [ms]. */
    nanoseconds_i32 gps_fractional_tow{0};       /**< Fractional TOW [-500000..500000 ns]. */
    /** @brief Signed GPS week number (`UBX-NAV-TIMEGPS`). */
    int16_t gps_week = 0;
    seconds_i8 leap_seconds{0};                  /**< GPS - UTC leap seconds [s]. */
    nanoseconds_u32 gps_time_accuracy{0U};       /**< Time accuracy estimate [ns]. */
    /** @brief Raw `UBX-NAV-TIMEGPS` validity bitmask (`towValid`, `weekValid`, `leapSValid`). */
    uint8_t gps_valid_flags = 0U;
    /** @brief True once at least one `UBX-NAV-TIMEGPS` frame has been merged. */
    bool gps_valid = false;

    // UBX-NAV-STATUS
    tow_milliseconds ttff{0U};                   /**< Time to first fix [ms]. */
    tow_milliseconds startup_elapsed{0U};        /**< Milliseconds since startup/reset [ms]. */
    /** @brief True once at least one `UBX-NAV-STATUS` frame has been merged. */
    bool ttff_valid = false;

    // UBX-NAV-TIMEUTC
    tow_milliseconds utc_tow{0U};                /**< GPS TOW of UTC calculation [ms]. */
    nanoseconds_u32 utc_accuracy{0U};            /**< UTC time accuracy estimate [ns]. */
    nanoseconds_i32 utc_nanosecond{0};           /**< Sub-second UTC fraction [-1e9..1e9 ns]. */
    /** @brief Broken-down UTC calendar timestamp (`UBX-NAV-TIMEUTC` or fallback `UBX-NAV-PVT`). */
    utc_timestamp utc{};
    /** @brief Raw `UBX-NAV-TIMEUTC` validity flags. */
    uint8_t utc_valid_flags = 0U;
    /** @brief True once UTC timing fields have been populated. */
    bool utc_valid = false;

    // UBX-NAV-CLOCK
    tow_milliseconds clock_tow{0U};              /**< GPS TOW [ms]. */
    nanoseconds_i32 clock_bias{0};               /**< Receiver clock bias [ns]. */
    nanoseconds_per_second clock_drift{0};       /**< Receiver clock drift [ns/s]. */
    nanoseconds_u32 clock_time_accuracy{0U};     /**< Time accuracy estimate [ns]. */
    picoseconds_per_second clock_frequency_accuracy{0U}; /**< Frequency accuracy estimate [ps/s]. */
    /** @brief True once at least one `UBX-NAV-CLOCK` frame has been merged. */
    bool clock_valid = false;

    /** @brief True when any constituent timing sub-block (`tp`, `gps`, `ttff`, `utc`, `clock`) is valid. */
    bool valid = false;
};

/** @brief Vehicle attitude solution populated from UBX-NAV-ATT. */
struct attitude
{
    /** @brief Logical host UART port index that decoded this `UBX-NAV-ATT` frame. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp [ms]. */
    milliseconds received_at{0};
    /** @brief Navigation epoch GPS time of week (`iTOW`) [ms]. */
    tow_milliseconds gps_time_of_week{0U};
    /** @brief `UBX-NAV-ATT` message payload version. */
    uint8_t version = 0U;
    /** @brief Vehicle roll angle [deg]. */
    degrees roll{0.0};
    /** @brief Vehicle pitch angle [deg]. */
    degrees pitch{0.0};
    /** @brief Vehicle heading angle [deg]. */
    degrees heading{0.0};
    /** @brief Vehicle roll accuracy estimate (1-sigma) [deg]. */
    degrees roll_accuracy{0.0};
    /** @brief Vehicle pitch accuracy estimate (1-sigma) [deg]. */
    degrees pitch_accuracy{0.0};
    /** @brief Vehicle heading accuracy estimate (1-sigma) [deg]. */
    degrees heading_accuracy{0.0};
    /** @brief True once populated from a valid `UBX-NAV-ATT` frame. */
    bool valid = false;
};

/** @brief Maximum number of external sensor channels stored in `dead_reckoning` / `dead_reckoning_input`. */
static constexpr castle::size_type max_dr_sensors = 32U;

/** @brief Per-sensor calibration and status from UBX-ESF-STATUS. */
struct dr_sensor_status
{
    /** @brief u-blox ESF sensor data type identifier (`sensStatus1.type`). */
    uint8_t type = 0U;
    /** @brief True when this sensor is used in the navigation fusion filter. */
    bool used = false;
    /** @brief True when this sensor is set up and ready without fatal errors. */
    bool ready = false;
    uint8_t calib_status = 0U;                   /**< 0=not calibrated, 1=calibrating, 2/3=calibrated. */
    uint8_t time_status = 0U;                    /**< 0=no data, 1=first byte, 2=event, 3=time tag. */
    hertz_u8 frequency{0U};                      /**< Observation frequency [Hz]. */
    /** @brief Fault bitmask (`badMeas`, `badTTag`, `missingMeas`, `noisyMeas`). */
    uint8_t faults = 0U;
};

/** @brief Compensated IMU dynamics and fusion status (UBX-ESF-INS + UBX-ESF-STATUS). */
struct dead_reckoning
{
    /** @brief Logical host UART port index maintaining this merged dead-reckoning record. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp of the latest `ESF-INS` or `ESF-STATUS` update [ms]. */
    milliseconds received_at{0};

    // UBX-ESF-INS
    /** @brief `UBX-ESF-INS` GPS time of week (`iTOW`) [ms]. */
    tow_milliseconds ins_time_of_week{0U};
    /** @brief Raw `UBX-ESF-INS` `bitfield0` validity and version flags. */
    uint32_t ins_bitfield0 = 0U;
    /** @brief Compensated vehicle x-axis angular rate [deg/s]. */
    degrees_per_second angular_rate_x{0.0};
    /** @brief Compensated vehicle y-axis angular rate [deg/s]. */
    degrees_per_second angular_rate_y{0.0};
    /** @brief Compensated vehicle z-axis angular rate [deg/s]. */
    degrees_per_second angular_rate_z{0.0};
    /** @brief Compensated vehicle x-axis longitudinal acceleration [m/s^2]. */
    meters_per_second_squared acceleration_x{0.0};
    /** @brief Compensated vehicle y-axis lateral acceleration [m/s^2]. */
    meters_per_second_squared acceleration_y{0.0};
    /** @brief Compensated vehicle z-axis vertical acceleration [m/s^2]. */
    meters_per_second_squared acceleration_z{0.0};
    /** @brief True once at least one `UBX-ESF-INS` frame has been merged. */
    bool ins_valid = false;

    // UBX-ESF-STATUS
    /** @brief `UBX-ESF-STATUS` GPS time of week (`iTOW`) [ms]. */
    tow_milliseconds status_time_of_week{0U};
    uint8_t fusion_mode = 0U;                    /**< 0=init, 1=fusion, 2=suspended, 3=disabled. */
    /** @brief Total number of sensors reported on the wire (`numSens`). */
    uint8_t reported_sensors = 0U;
    /** @brief Per-sensor calibration, rate, and fault table (up to `max_dr_sensors`). */
    castle::dsa::vector<dr_sensor_status, max_dr_sensors> sensors{};
    /** @brief True once at least one `UBX-ESF-STATUS` frame has been merged. */
    bool status_valid = false;

    /** @brief True when either `ins_valid` or `status_valid` holds. */
    bool valid = false;
};

/** @brief One external sensor measurement from/for UBX-ESF-MEAS. */
struct dr_sensor_measurement
{
    /** @brief u-blox ESF sensor data type code (e.g. `5`=z-gyro, `6..9`=wheel ticks, `10`=speed, `11`=temp). */
    uint8_t type = 0U;
    int32_t raw_value = 0;                       /**< Sign-extended 24-bit dataField. */
    double value = 0.0;                          /**< Scaled physical value per sensor type. */
};

/** @brief External sensor fusion measurement batch (UBX-ESF-MEAS). */
struct dead_reckoning_input
{
    /** @brief Logical host UART port index where `UBX-ESF-MEAS` arrived or was transmitted. */
    port_index source_port = control_port;
    /** @brief Monotonic timestamp when this batch was received or submitted [ms]. */
    milliseconds received_at{0};
    tow_milliseconds time_tag{0U};               /**< External sensor time tag [ms]. */
    tow_milliseconds calibrated_time_tag{0U};    /**< Receiver calibrated local time [ms]. */
    /** @brief Raw `UBX-ESF-MEAS` `flags` bitmask (time-mark source/edge and calibration-tag bit). */
    uint16_t flags = 0U;
    /** @brief Identification number of the external data provider (`id`). */
    uint16_t provider_id = 0U;
    /** @brief True when `calibrated_time_tag` is present and valid (`calibTtagValid`). */
    bool calibrated_time_tag_valid = false;
    /** @brief True when wheel-tick polarity bit or negative speed indicates reverse motion. */
    bool wheeltick_dir_backward = false;
    /** @brief Sensor measurement samples contained in this batch (up to `max_dr_sensors`). */
    castle::dsa::vector<dr_sensor_measurement, max_dr_sensors> sensors{};
    /** @brief True when populated from a decoded or submitted `UBX-ESF-MEAS` batch. */
    bool valid = false;
};

/** @brief Maximum number of satellites stored in a `raw_measurements` (`UBX-RXM-MEASX`) batch. */
static constexpr castle::size_type max_measx_satellites = 64U;

/** @brief Per-satellite raw RRLP measurement block from UBX-RXM-MEASX. */
struct raw_sv_measurement
{
    /** @brief Constellation identifier (`gnssId`). */
    uint8_t gnss_id = 0U;
    /** @brief Space vehicle identifier (`svId`). */
    uint8_t sv_id = 0U;
    decibel_hertz cno{0U};                       /**< Carrier-to-noise ratio [dBHz]. */
    uint8_t multipath_indicator = 0U;            /**< 0=not measured, 1=low, 2=medium, 3=high. */
    int32_t doppler_ms_raw = 0;                  /**< Raw Doppler velocity [0.04 m/s]. */
    int32_t doppler_hz_raw = 0;                  /**< Raw Doppler frequency [0.2 Hz]. */
    meters_per_second doppler_speed{0.0};        /**< Doppler velocity [m/s]. */
    hertz doppler_frequency{0.0};                /**< Doppler frequency [Hz]. */
    uint16_t whole_chips = 0U;                   /**< Whole code phase [chips]. */
    uint16_t frac_chips = 0U;                    /**< Fractional code phase [chips/1024]. */
    uint32_t code_phase_raw = 0U;                /**< Raw code phase [2^-21 ms]. */
    fractional_milliseconds code_phase{0.0};     /**< Code phase [ms]. */
    milliseconds_u8 int_code_phase{0U};          /**< Integer part of code phase [ms]. */
    uint8_t pseudorange_rms_error_index = 0U;    /**< RRLP pseudorange RMS error index (0..63). */
};

/** @brief Satellite raw measurement batch populated from UBX-RXM-MEASX. */
struct raw_measurements
{
    /** @brief Logical host UART port index that decoded this `UBX-RXM-MEASX` frame. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp [ms]. */
    milliseconds received_at{0};
    /** @brief GPS time of week [ms]. */
    tow_milliseconds gps_tow{0U};
    /** @brief GLONASS time of week [ms]. */
    tow_milliseconds glo_tow{0U};
    /** @brief BeiDou time of week [ms]. */
    tow_milliseconds bds_tow{0U};
    /** @brief QZSS time of week [ms]. */
    tow_milliseconds qzss_tow{0U};
    uint16_t gps_tow_acc_raw = 0U;               /**< Raw TOW accuracy [2^-4 ms]; 0xFFFF = > 4 s. */
    /** @brief Raw GLONASS TOW accuracy (`[2^-4 ms]`). */
    uint16_t glo_tow_acc_raw = 0U;
    /** @brief Raw BeiDou TOW accuracy (`[2^-4 ms]`). */
    uint16_t bds_tow_acc_raw = 0U;
    /** @brief Raw QZSS TOW accuracy (`[2^-4 ms]`). */
    uint16_t qzss_tow_acc_raw = 0U;
    /** @brief Scaled GPS TOW accuracy [ms]. */
    fractional_milliseconds gps_tow_accuracy{0.0};
    /** @brief Scaled GLONASS TOW accuracy [ms]. */
    fractional_milliseconds glo_tow_accuracy{0.0};
    /** @brief Scaled BeiDou TOW accuracy [ms]. */
    fractional_milliseconds bds_tow_accuracy{0.0};
    /** @brief Scaled QZSS TOW accuracy [ms]. */
    fractional_milliseconds qzss_tow_accuracy{0.0};
    /** @brief Raw `UBX-RXM-MEASX` flags (`towSet` bits). */
    uint8_t flags = 0U;
    /** @brief Number of satellite measurements reported on the wire (`numSV`). */
    uint8_t reported = 0U;
    /** @brief Stored per-satellite measurement blocks (up to `max_measx_satellites`). */
    castle::dsa::vector<raw_sv_measurement, max_measx_satellites> list{};
    /** @brief True once populated from a valid `UBX-RXM-MEASX` frame. */
    bool valid = false;
};

/** @brief Maximum number of sub-measurements stored in one `rxm_tm` (`UBX-RXM-TM`) record. */
static constexpr castle::size_type max_tm_measurements = 100U;

/** @brief One sub-measurement time-mark entry populated from UBX-RXM-TM. */
struct rxm_tm_measurement
{
    uint32_t edge_info = 0U;                     /**< Edge info bitfield (X4 edgeInfo). */
    uint16_t count = 0U;                         /**< Rising/falling edge counter. */
    weeks_u16 week{0U};                          /**< Week number [weeks]. */
    tow_milliseconds tow_ms{0U};                 /**< Time of week [ms]. */
    picoseconds_u32 tow_sub_ms{0U};              /**< Sub-millisecond fraction towSubMsR [ps]. */
};

/** @brief Time-mark measurement batch populated from UBX-RXM-TM (direct or SEC-CRC wrapped). */
struct rxm_tm
{
    /** @brief Logical host UART port index that decoded this `UBX-RXM-TM` frame. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp [ms]. */
    milliseconds received_at{0};
    /** @brief `UBX-RXM-TM` message version. */
    uint8_t version = 0U;
    uint8_t reported = 0U;                       /**< On-wire numMeas; may exceed stored capacity. */
    bool crc_encapsulated = false;               /**< True when unwrapped from UBX-SEC-CRC (0x27 0x0B). */
    /** @brief `UBX-SEC-CRC` wrapper version when `crc_encapsulated` is true. */
    uint8_t sec_version = 0U;
    /** @brief `UBX-SEC-CRC` rolling frame counter when `crc_encapsulated` is true. */
    uint16_t sec_counter = 0U;
    /** @brief Verified 32-bit CRC from `UBX-SEC-CRC` when `crc_encapsulated` is true. */
    uint32_t sec_crc32 = 0U;
    /** @brief True once populated from a valid `UBX-RXM-TM` frame. */
    bool valid = false;
    /** @brief Stored rising/falling edge time-mark entries (up to `max_tm_measurements`). */
    castle::dsa::vector<rxm_tm_measurement, max_tm_measurements> measurements{};
};

/** @brief Maximum number of receiver I/O ports stored from `UBX-MON-IO`. */
static constexpr castle::size_type max_mon_io_ports = 8U;
/** @brief Number of receiver target communication ports reported in `UBX-MON-TXBUF`. */
static constexpr castle::size_type mon_txbuf_targets = 6U;
/** @brief Maximum number of RF spectrum analyzer blocks stored from `UBX-MON-SPAN`. */
static constexpr castle::size_type max_mon_span_blocks = 4U;

/** @brief Per-port I/O counters populated from UBX-MON-IO. */
struct mon_io_port
{
    /** @brief Cumulative bytes received by this receiver port. */
    uint32_t rx_bytes = 0U;
    /** @brief Cumulative bytes transmitted by this receiver port. */
    uint32_t tx_bytes = 0U;
    /** @brief Cumulative UART parity error count on the receiver port. */
    uint16_t parity_errs = 0U;
    /** @brief Cumulative UART framing error count on the receiver port. */
    uint16_t framing_errs = 0U;
    /** @brief Cumulative receive FIFO overrun error count on the receiver port. */
    uint16_t overrun_errs = 0U;
    /** @brief Cumulative UART break condition count on the receiver port. */
    uint16_t break_cond = 0U;
    /** @brief Receiver RX busy indicator. */
    uint8_t rx_busy = 0U;
    /** @brief Receiver TX busy indicator. */
    uint8_t tx_busy = 0U;
};

/** @brief Transmitter buffer statistics populated from UBX-MON-TXBUF. */
struct mon_txbuf_info
{
    /** @brief Bytes currently pending in each target port's TX buffer. */
    castle::dsa::array<uint16_t, mon_txbuf_targets> pending{};
    /** @brief Maximum TX buffer usage (%) during the last period per target. */
    castle::dsa::array<uint8_t, mon_txbuf_targets> usage{};
    /** @brief All-time peak TX buffer usage (%) per target. */
    castle::dsa::array<uint8_t, mon_txbuf_targets> peak_usage{};
    /** @brief Last-period maximum usage (%) across all TX buffer targets combined. */
    uint8_t total_usage = 0U;
    /** @brief All-time peak usage (%) across all TX buffer targets combined. */
    uint8_t total_peak_usage = 0U;
    /** @brief Buffer allocation/limit error bitmask (`UBX-MON-TXBUF`). */
    uint8_t errors = 0U;
};

/** @brief Per-RF-block spectrum summary populated from UBX-MON-SPAN. */
struct mon_span_rf_info
{
    /** @brief Observed RF spectrum span [Hz]. */
    hertz_u32 span{0U};
    /** @brief Spectrum frequency bin resolution [Hz]. */
    hertz_u32 resolution{0U};
    /** @brief RF center frequency of the analyzed band [Hz]. */
    hertz_u32 center_frequency{0U};
    decibels_u8 pga{0U};                         /**< Programmable gain amplifier gain [dB]. */
};

/** @brief Combined receiver monitor data (UBX-MON-IO + UBX-MON-TXBUF + UBX-MON-SPAN). */
struct monitor
{
    /** @brief Logical host UART port index maintaining this merged monitor state. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp of the latest `MON-*` update [ms]. */
    milliseconds received_at{0};

    /** @brief Per-receiver-port I/O statistics from `UBX-MON-IO`. */
    castle::dsa::vector<mon_io_port, max_mon_io_ports> ports{};
    /** @brief True once at least one `UBX-MON-IO` frame has been merged. */
    bool io_valid = false;

    /** @brief TX buffer utilization snapshot from `UBX-MON-TXBUF`. */
    mon_txbuf_info txbuf{};
    /** @brief True once at least one `UBX-MON-TXBUF` frame has been merged. */
    bool txbuf_valid = false;

    /** @brief Total number of RF blocks reported on the wire in `UBX-MON-SPAN`. */
    uint8_t reported_rf_blocks = 0U;
    /** @brief Stored RF block summaries from `UBX-MON-SPAN` (up to `max_mon_span_blocks`). */
    castle::dsa::vector<mon_span_rf_info, max_mon_span_blocks> rf_blocks{};
    /** @brief True once at least one `UBX-MON-SPAN` frame has been merged. */
    bool span_valid = false;

    /** @brief True when any of `io_valid`, `txbuf_valid`, or `span_valid` is true. */
    bool valid = false;
};

/**
 * @brief RF interference / jamming severity reported by `UBX-SEC-SIG`.
 */
enum class jamming_state : uint8_t
{
    /** @brief Jamming state unknown or uninitialized. */
    unknown = 0U,
    /** @brief Nominal RF environment; no significant interference detected. */
    no_jamming = 1U,
    /** @brief Interference warning; tracking still possible but degraded. */
    warning = 2U,
    /** @brief Critical interference; receiver cannot track GNSS signals reliably. */
    critical = 3U
};

/**
 * @brief GNSS signal spoofing detection state reported by `UBX-SEC-SIG`.
 */
enum class spoofing_state : uint8_t
{
    /** @brief Spoofing detection state unknown or disabled. */
    unknown = 0U,
    /** @brief No spoofing indicators detected. */
    no_spoofing = 1U,
    /** @brief Single spoofing indicator triggered (`indicated`). */
    indicated = 2U,
    /** @brief Multiple spoofing cross-checks confirmed spoofing (`affirmed`). */
    affirmed = 3U
};

/**
 * @brief Converts a `jamming_state` enumerator into a static snake_case string for logs.
 *
 * @param value Jamming state to stringify.
 * @return Null-terminated static string literal.
 */
inline const char* to_string(jamming_state value) noexcept
{
    switch (value)
    {
        case jamming_state::no_jamming: { return "no_jamming"; }
        case jamming_state::warning: { return "warning"; }
        case jamming_state::critical: { return "critical"; }
        case jamming_state::unknown: { break; }
    }
    return "unknown";
}

/**
 * @brief Converts a `spoofing_state` enumerator into a static snake_case string for logs.
 *
 * @param value Spoofing state to stringify.
 * @return Null-terminated static string literal.
 */
inline const char* to_string(spoofing_state value) noexcept
{
    switch (value)
    {
        case spoofing_state::no_spoofing: { return "no_spoofing"; }
        case spoofing_state::indicated: { return "indicated"; }
        case spoofing_state::affirmed: { return "affirmed"; }
        case spoofing_state::unknown: { break; }
    }
    return "unknown";
}

/** @brief Signal security (jamming / spoofing) indicator populated from UBX-SEC-SIG. */
struct security
{
    /** @brief Logical host UART port index that decoded this `UBX-SEC-SIG` frame. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp [ms]. */
    milliseconds received_at{0};
    /** @brief `UBX-SEC-SIG` message version. */
    uint8_t version = 0U;
    /** @brief Raw jamming flags byte (`jamFlags`). */
    uint8_t jam_flags = 0U;
    /** @brief True when receiver jamming detection is enabled. */
    bool jam_detection_enabled = false;
    /** @brief Decoded jamming severity level. */
    jamming_state jamming = jamming_state::unknown;
    /** @brief Raw spoofing flags byte (`spfFlags`). */
    uint8_t spf_flags = 0U;
    /** @brief True when receiver spoofing detection is enabled. */
    bool spf_detection_enabled = false;
    /** @brief Decoded spoofing detection state. */
    spoofing_state spoofing = spoofing_state::unknown;
    /** @brief True once populated from a valid `UBX-SEC-SIG` frame. */
    bool valid = false;
};

/**
 * @brief Receiver internal reference ellipsoid classification resolved from `CFG-NAVSPG-USRDAT*`.
 */
enum class reference_datum_id : uint8_t
{
    /** @brief Custom datum enabled, but semi-major axis or flattening has not yet been observed. */
    unknown = 0U,
    /** @brief Standard WGS-84 ellipsoid (`a = 6378137.0 m`, `1/f = 298.257223563`). */
    wgs84 = 1U,
    /** @brief GLONASS PZ-90.11 ellipsoid (`a = 6378136.0 m`, `1/f = 298.257839303`). */
    pz90 = 2U,
    /** @brief Custom user-defined ellipsoid parameters active in the receiver. */
    user_defined = 255U
};

/**
 * @brief Converts a `reference_datum_id` into a human-readable datum label (`"WGS-84"`, `"PZ-90.11"`, etc.).
 *
 * @param value Reference datum ID to format.
 * @return Static null-terminated string literal.
 */
inline const char* to_string(reference_datum_id value) noexcept
{
    switch (value)
    {
        case reference_datum_id::wgs84: { return "WGS-84"; }
        case reference_datum_id::pz90: { return "PZ-90.11"; }
        case reference_datum_id::user_defined: { return "User-Defined"; }
        case reference_datum_id::unknown: { break; }
    }
    return "Unknown";
}

/** @brief Active receiver reference ellipsoid datum (CFG-NAVSPG-USRDAT via UBX-CFG-VALGET). */
struct datum_info
{
    /** @brief Monotonic reception timestamp of the `UBX-CFG-VALGET` datum response [ms]. */
    milliseconds received_at{0};
    bool usrdat_enabled = false;                 /**< False -> receiver uses internal WGS-84. */
    /** @brief Classified ellipsoid identifier. */
    reference_datum_id id = reference_datum_id::wgs84;
    /** @brief Human-readable ellipsoid name matching `id`. */
    castle::dsa::string<16U> name{};
    meters semi_major_axis{0.0};                 /**< Ellipsoid semi-major axis maja [m]. */
    double inverse_flattening = 0.0;             /**< Inverse flattening flat (1/f). */
    /** @brief True once at least one `CFG-NAVSPG-USRDAT*` key response has been processed. */
    bool valid = false;
};

/** @brief Per-satellite sky-view entry from NMEA GSV sentences. */
struct nmea_satellite
{
    /** @brief NMEA satellite PRN / SV identifier. */
    uint8_t sv_id = 0U;
    elevation_degrees elevation{0};              /**< Elevation above horizon [deg]. */
    azimuth_degrees azimuth{0};                  /**< Azimuth from true north [0..359 deg]. */
    decibel_hertz snr{0U};                       /**< Signal-to-noise ratio [dBHz]; 0 if untracked. */
};

/** @brief Aggregated NMEA 0183 navigation data (GGA + RMC + GSA + VTG + GSV; datum-shifted). */
struct nmea_data
{
    /** @brief Logical host UART port index maintaining this merged NMEA state. */
    port_index source_port = control_port;
    /** @brief Monotonic reception timestamp of the latest NMEA sentence [ms]. */
    milliseconds received_at{0};
    /** @brief Two-character NMEA talker ID of the latest sentence (e.g. `"GN"`, `"GP"`, `"GB"`). */
    castle::dsa::string<4U> talker{};

    // GGA
    /** @brief Coordinate datum of `position` (`gcj02` inside mainland China when enabled, else `wgs84`). */
    datum coordinate_datum = datum::wgs84;
    /** @brief Consumer-facing horizontal position (datum-shifted when applicable). */
    geo_position position{};
    /** @brief Unshifted WGS-84 horizontal position decoded from GGA/RMC. */
    geo_position wgs84{};
    meters altitude_msl{0.0};                    /**< Altitude above MSL [m]. */
    meters geoid_separation{0.0};                /**< Geoid undulation [m]. */
    uint8_t fix_quality = 0U;                    /**< 0=invalid, 1=GPS, 2=DGPS, 4=RTK-fix, 5=RTK-float. */
    /** @brief Number of satellites in use reported by GGA. */
    uint8_t satellites_used = 0U;

    // RMC
    knots speed_knots{0.0};                      /**< Speed over ground [knots]. */
    degrees course_true{0.0};                    /**< True course over ground [deg]. */
    /** @brief True when RMC status is `'A'` (active/valid), false when `'V'` (void/warning). */
    bool rmc_status_active = false;
    /** @brief Integer `hhmmss` UTC time token from GGA/RMC. */
    uint32_t utc_time_hhmmss = 0U;
    /** @brief Integer `ddmmyy` UTC date token from RMC. */
    uint32_t utc_date_ddmmyy = 0U;

    // GSA (and GGA HDOP)
    uint8_t nav_mode = 0U;                       /**< 1=no fix, 2=2D, 3=3D. */
    /** @brief Position dilution of precision from GSA. */
    double pdop = 0.0;
    /** @brief Horizontal dilution of precision from GGA/GSA. */
    double hdop = 0.0;
    /** @brief Vertical dilution of precision from GSA. */
    double vdop = 0.0;

    // VTG
    kilometers_per_hour speed_kmph{0.0};         /**< Speed over ground [km/h]. */
    degrees course_magnetic{0.0};                /**< Magnetic course over ground [deg]. */
    /** @brief True when VTG provided a valid magnetic course field. */
    bool course_magnetic_valid = false;

    // GSV
    /** @brief Total satellites in view reported by the latest completed GSV cycle. */
    uint8_t satellites_in_view = 0U;
    /** @brief Satellites collected from the latest completed GSV multi-sentence sequence. */
    castle::dsa::vector<nmea_satellite, max_satellites> satellites{};

    bool fix_valid = false;                      /**< GGA quality > 0 and RMC status active. */
    bool valid = false;                          /**< Populated by at least one NMEA sentence. */
};

/**
 * @brief Progress states of `hal::ubx_controller` receiver configuration synchronization.
 */
enum class sync_state : uint8_t
{
    /** @brief Sync disabled, not started, or skipped (e.g. during `.rec` replay). */
    idle = 0U,
    /** @brief Reading and parsing the desired INI configuration file from storage. */
    loading = 1U,
    /** @brief Polling current receiver RAM values via `UBX-CFG-VALGET`. */
    reading = 2U,
    /** @brief Applying differing keys via `UBX-CFG-VALSET` and awaiting `ACK-ACK`. */
    writing = 3U,
    /** @brief All desired configuration chunks verified and synchronized on the receiver. */
    synced = 4U,
    /** @brief Last synchronization attempt failed; delayed retry scheduled. */
    failed = 5U
};

/**
 * @brief Converts a `sync_state` enumerator into a lowercase static string for logs.
 *
 * @param value Synchronization state to stringify.
 * @return Static null-terminated string literal.
 */
inline const char* to_string(sync_state value) noexcept
{
    switch (value)
    {
        case sync_state::loading: { return "loading"; }
        case sync_state::reading: { return "reading"; }
        case sync_state::writing: { return "writing"; }
        case sync_state::synced: { return "synced"; }
        case sync_state::failed: { return "failed"; }
        case sync_state::idle: { break; }
    }
    return "idle";
}

/** @brief Link statistics of one UART port. */
struct port_status
{
    /** @brief True when this port is configured enabled and backed by a UART or replay source. */
    bool enabled = false;
    /** @brief True when the underlying UART descriptor or `.rec` replay file is currently open. */
    bool open = false;
    /** @brief Cumulative raw bytes read on this port since service start. */
    uint64_t rx_bytes = 0U;
    milliseconds last_rx{0};            /**< Monotonic time of the last received byte (0 = never). */
    /** @brief Cumulative Fletcher-16 verified UBX frames decoded on this port. */
    uint32_t ubx_frames = 0U;
    /** @brief Cumulative UBX framing/checksum parse errors observed on this port. */
    uint32_t ubx_errors = 0U;
    /** @brief Cumulative NMEA sentences decoded on this port. */
    uint32_t nmea_sentences = 0U;
    /** @brief Cumulative NMEA framing/checksum parse errors observed on this port. */
    uint32_t nmea_errors = 0U;
    /** @brief Number of successful port/file opens on this port. */
    uint32_t open_count = 0U;
    /** @brief Number of failed UART open attempts on this port. */
    uint32_t open_failures = 0U;
    uint32_t baud_rate = 0U;            /**< Line speed in use (detected rate when auto-baud moved it). */
};

/** @brief HAL operation status, published periodically by gnss_hal. */
struct hal_status
{
    /** @brief Monotonic timestamp when this `hal_status` snapshot was published [ms]. */
    milliseconds stamp{0};
    /** @brief Per-UART-port link, framing, and baud statistics. */
    castle::dsa::array<port_status, max_ports> ports{};
    /** @brief Current state of `ubx_controller` configuration synchronization. */
    sync_state config_sync = sync_state::idle;
    /** @brief Cumulative synchronization attempts started since boot. */
    uint32_t config_sync_attempts = 0U;
    /** @brief Total desired configuration keys loaded from the INI file. */
    uint16_t config_items = 0U;
    /** @brief Number of configuration keys modified on the receiver during the last completed sync. */
    uint16_t config_items_changed = 0U;
    /** @brief Most recent recovery action executed by `gnss_hal`. */
    recovery_level last_recovery = recovery_level::none;
    /** @brief True while a tick-driven recovery `action_sequence` is actively executing. */
    bool recovery_active = false;
    /** @brief True while `hal::recorder` is actively capturing raw UART streams to `.rec` files. */
    bool recording = false;
    /** @brief True while `gnss_transport` is operating in `.rec` stream replay mode. */
    bool replaying = false;
    /** @brief True when replay mode is active and every enabled port has reached non-looping EOF. */
    bool replay_finished = false;
    /** @brief Monotonically incremented counter bumped on every live <-> replay mode switch. */
    uint32_t mode_generation = 0U;
    castle::dsa::array<uint32_t, 4U> recovery_count{};   /**< Indexed by recovery_level. */
};

/** @brief Receiver identification (UBX-MON-VER). */
struct receiver_info
{
    /** @brief Monotonic reception timestamp of the `UBX-MON-VER` frame [ms]. */
    milliseconds received_at{0};
    /** @brief Null-trimmed receiver firmware version string (`swVersion`). */
    castle::dsa::string<32U> software_version{};
    /** @brief Null-trimmed receiver hardware generation string (`hwVersion`). */
    castle::dsa::string<16U> hardware_version{};
    /** @brief Protocol version extracted from `PROTVER=` extension field (e.g. `"29.20"`). */
    castle::dsa::string<32U> protocol_version{};
    /** @brief Module name extracted from `MOD=` extension field (e.g. `"ZED-F9K"`). */
    castle::dsa::string<32U> module{};
};

/** @brief Health state maintained by the diagnostic feature. */
struct diagnostic_status
{
    /** @brief Monotonic timestamp when this diagnostic status was published [ms]. */
    milliseconds stamp{0};
    bool no_data_active = false;        /**< DTC: no UART byte for the level-1 time. */
    bool no_pvt_active = false;         /**< DTC: no PVT update for the level-1 time. */
    /** @brief Current `max(silent_for, no_pvt_for)` stall duration [ms]. */
    milliseconds stalled_for{0};
    /** @brief Highest recovery escalation level triggered during the current fault episode. */
    recovery_level escalation = recovery_level::none;
    /** @brief Cumulative number of `GNSS_NO_DATA` DTC activations since start. */
    uint32_t no_data_count = 0U;
    /** @brief Cumulative number of `GNSS_NO_PVT` DTC activations since start. */
    uint32_t no_pvt_count = 0U;
};

/** @brief Identifiers for data-store resources and public service/HAL APIs tracked by `statistic`. */
enum class resource_id : uint8_t
{
    store_location = 0U,
    store_satellites = 1U,
    store_dop = 2U,
    store_timing = 3U,
    store_attitude = 4U,
    store_dead_reckoning = 5U,
    store_dead_reckoning_input = 6U,
    store_raw_measurements = 7U,
    store_rxm_tm = 8U,
    store_monitor = 9U,
    store_security = 10U,
    store_datum_info = 11U,
    store_nmea_data = 12U,
    store_hal_status = 13U,
    store_receiver_info = 14U,
    store_diagnostic_status = 15U,
    waypoint_get_latest = 16U,
    hal_restart_receiver = 17U,
    hal_query_datum = 18U,
    hal_submit_dr_input = 19U,
    hal_enable_recording = 20U,
    hal_disable_recording = 21U,
    hal_enable_replay = 22U,
    hal_disable_replay = 23U,
    hal_request_recovery = 24U,
    service_suspend = 25U,
    service_resume = 26U,
    statistic_query = 27U,
    hal_send_valset = 28U,
    remote_config_apply = 29U
};

/** @brief Total number of enumerators in `resource_id` (sizes atomic request counter arrays). */
static constexpr castle::size_type resource_count = 30U;

/**
 * @brief Converts a `resource_id` enumerator to its qualified `"component::name"` label for telemetry logs.
 *
 * @param value Resource or API identifier.
 * @return Static null-terminated string literal (`"unknown"` if out of range).
 */
inline const char* to_string(resource_id value) noexcept
{
    switch (value)
    {
        case resource_id::store_location: { return "store::location"; }
        case resource_id::store_satellites: { return "store::satellites"; }
        case resource_id::store_dop: { return "store::dop"; }
        case resource_id::store_timing: { return "store::timing"; }
        case resource_id::store_attitude: { return "store::attitude"; }
        case resource_id::store_dead_reckoning: { return "store::dead_reckoning"; }
        case resource_id::store_dead_reckoning_input: { return "store::dead_reckoning_input"; }
        case resource_id::store_raw_measurements: { return "store::raw_measurements"; }
        case resource_id::store_rxm_tm: { return "store::rxm_tm"; }
        case resource_id::store_monitor: { return "store::monitor"; }
        case resource_id::store_security: { return "store::security"; }
        case resource_id::store_datum_info: { return "store::datum_info"; }
        case resource_id::store_nmea_data: { return "store::nmea_data"; }
        case resource_id::store_hal_status: { return "store::hal_status"; }
        case resource_id::store_receiver_info: { return "store::receiver_info"; }
        case resource_id::store_diagnostic_status: { return "store::diagnostic_status"; }
        case resource_id::waypoint_get_latest: { return "waypoint_list::get_latest_waypoints"; }
        case resource_id::hal_restart_receiver: { return "gnss_hal::restart_receiver"; }
        case resource_id::hal_query_datum: { return "gnss_hal::query_datum"; }
        case resource_id::hal_submit_dr_input: { return "gnss_hal::submit_dead_reckoning_input"; }
        case resource_id::hal_enable_recording: { return "gnss_hal::enable_recording"; }
        case resource_id::hal_disable_recording: { return "gnss_hal::disable_recording"; }
        case resource_id::hal_enable_replay: { return "gnss_hal::enable_replay"; }
        case resource_id::hal_disable_replay: { return "gnss_hal::disable_replay"; }
        case resource_id::hal_request_recovery: { return "gnss_hal::request_recovery"; }
        case resource_id::service_suspend: { return "location_service::suspend"; }
        case resource_id::service_resume: { return "location_service::resume"; }
        case resource_id::statistic_query: { return "statistic::latest_report"; }
        case resource_id::hal_send_valset: { return "gnss_hal::send_valset"; }
        case resource_id::remote_config_apply: { return "remote_config::apply"; }
    }
    return "unknown";
}

} // namespace data
} // namespace gnss

#endif // GNSS_DATA_TYPES_HPP
