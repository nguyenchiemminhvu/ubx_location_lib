/**
 * @file location_logger.hpp
 * @brief Feature subscribing to every central data-store slot and logging all structs and fields.
 *
 * Runs on its own thread so console latency (often a slow serial console on targets) never
 * reaches the UART receive threads. Logs every published data-pool struct and its constituent
 * fields (leaving PVT position/kinematic fields empty when no fix is available, and throttling
 * the 200 ms hal_status heartbeat to transitions and 5 s intervals).
 */
#ifndef GNSS_SERVICE_LOCATION_LOGGER_HPP
#define GNSS_SERVICE_LOCATION_LOGGER_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/service/feature.hpp"

namespace gnss
{
namespace service
{

/**
 * @brief Asynchronous service-layer consumer that logs all 16 `data::store` slots on its own thread.
 *
 * Decouples potentially slow console/serial logging from 2 Mbaud UART receive threads via
 * `service::feature`'s coalescing bitmask inbox. Formats empty kinematic/position placeholders when
 * `location::valid` is false and throttles 200 ms `hal_status` heartbeats to state transitions or
 * 5-second summaries.
 */
class location_logger final
    : public feature<location_logger, 16U, static_cast<castle::size_type>(GNSS_CFG_LOCATION_LOGGER_STACK_SIZE)>
{
    friend class feature<location_logger, 16U, static_cast<castle::size_type>(GNSS_CFG_LOCATION_LOGGER_STACK_SIZE)>;

public:
    /**
     * @brief Constructs the logger bound to `store` using built-in `default_config_`.
     *
     * @param store Central data store to observe and read snapshots from.
     */
    explicit location_logger(data::store& store) noexcept;
    /**
     * @brief Constructs the logger bound to `config` and `store` (used by `service_graph`).
     *
     * @param config Logger enable configuration node.
     * @param store Central data store to observe and read snapshots from.
     */
    location_logger(const config::logger_config& config, data::store& store) noexcept;

    /**
     * @brief Subscribes to all per-port and global `data::store` slots and attaches observers, or
     *        stops its worker thread when `config_.enabled` is false.
     *
     * @return `castle::status::ok` on success, or an attachment/thread error code.
     */
    castle::status init() noexcept;

private:
    /** @brief Feature-thread callback dispatching each updated per-port and global slot to its formatter. */
    void on_updates(const update_set& changes) noexcept;
    /** @brief Formats and logs the latest `data::location` snapshot for `port_idx`. */
    void on_location_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::satellites` sky-view snapshot for `port_idx`. */
    void on_satellites_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::dop` dilution-of-precision snapshot for `port_idx`. */
    void on_dop_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::timing` merged timing snapshot for `port_idx`. */
    void on_timing_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::attitude` vehicle attitude snapshot for `port_idx`. */
    void on_attitude_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::dead_reckoning` IMU/fusion snapshot for `port_idx`. */
    void on_dead_reckoning_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::dead_reckoning_input` (`ESF-MEAS`) snapshot for `port_idx`. */
    void on_dead_reckoning_input_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::raw_measurements` (`RXM-MEASX`) snapshot for `port_idx`. */
    void on_raw_measurements_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::rxm_tm` time-mark snapshot for `port_idx`. */
    void on_rxm_tm_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::monitor` (`MON-IO`/`TXBUF`/`SPAN`) snapshot for `port_idx`. */
    void on_monitor_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest `data::security` jamming/spoofing snapshot for `port_idx`. */
    void on_security_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs the latest global `data::datum_info` reference-ellipsoid snapshot. */
    void on_datum_info_updated() noexcept;
    /** @brief Formats and logs the latest merged `data::nmea_data` snapshot for `port_idx`. */
    void on_nmea_data_updated(port_index port_idx) noexcept;
    /** @brief Formats and logs global `data::hal_status` on state transitions or every 5 seconds. */
    void on_hal_status_updated() noexcept;
    /** @brief Formats and logs the latest global `data::receiver_info` (`MON-VER`) snapshot. */
    void on_receiver_info_updated() noexcept;
    /** @brief Formats and logs the latest global `data::diagnostic_status` snapshot. */
    void on_diagnostic_status_updated() noexcept;

    /** @brief Fallback configuration owned locally when constructed without an external `logger_config`. */
    config::logger_config default_config_{};
    /** @brief Active configuration reference controlling whether the logger is enabled. */
    const config::logger_config& config_;
    /** @brief Monotonic timestamp (`hal_status::stamp`) of the last emitted `hal_status` summary [ms]. */
    gnss::milliseconds last_summary_{0};
    /** @brief Previously logged `ubx_controller` sync state for transition detection. */
    data::sync_state last_sync_ = data::sync_state::idle;
    /** @brief Previously logged `last_recovery` level for transition detection. */
    recovery_level last_recovery_ = recovery_level::none;
    /** @brief Previously logged `recovery_active` flag for transition detection. */
    bool last_recovery_active_ = false;
    /** @brief Previously logged raw recording active state for transition detection. */
    bool last_recording_ = false;
    /** @brief Previously logged `.rec` replay active state for transition detection. */
    bool last_replaying_ = false;
    /** @brief True after the initial `hal_status` snapshot has been logged at least once. */
    bool hal_logged_ = false;
};

} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_LOCATION_LOGGER_HPP
