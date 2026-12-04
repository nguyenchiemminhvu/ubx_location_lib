/**
 * @file china_service.hpp
 * @brief WGS-84 to GCJ-02 shift for positions inside mainland China.
 *
 * The receiver outputs WGS-84. Maps inside mainland China use GCJ-02, so every position is passed
 * through `to_consumer()` before it is published: consumers never see an unshifted Chinese
 * coordinate. The region test uses Castle polygon geofences (inclusion rectangles minus
 * exclusion rectangles: Taiwan, northern Vietnam/Laos, Mongolia/Russia borders) instead of the
 * coarse GCJ-02 bounding box, which also covers Korea, Japan and Vietnam. The shift itself is
 * `castle::geodetic::wgs84_to_gcj02()`. Stateless after construction: safe from any thread.
 */
#ifndef GNSS_SERVICE_CHINA_SERVICE_HPP
#define GNSS_SERVICE_CHINA_SERVICE_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/data/types.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle_ext/geodetic/geofence.hpp"

namespace gnss
{
namespace service
{

/**
 * @brief Stateless geodetic region classifier and WGS-84 to GCJ-02 coordinate transformer.
 *
 * Precomputes 6 inclusion rectangles and 6 exclusion rectangles at construction time so
 * `inside_china()` and `to_consumer()` execute concurrently from any UART receiver thread
 * without locks or dynamic memory allocation.
 */
class china_service final : public core::component<china_service>
{
public:
    /** @brief Number of mainland-China inclusion bounding boxes. */
    static constexpr castle::size_type region_count = 6U;
    /** @brief Number of border/island exclusion bounding boxes carved out of `regions_`. */
    static constexpr castle::size_type exclusion_count = 6U;

    /**
     * @brief Result of transforming a raw receiver WGS-84 position for consumer publication.
     */
    struct shifted
    {
        /** @brief Consumer horizontal coordinates (GCJ-02 when shifted, WGS-84 otherwise). */
        data::geo_position position{};
        /** @brief Coordinate reference datum describing `position`. */
        data::datum coordinate_datum = data::datum::wgs84;
    };

    /**
     * @brief Builds inclusion and exclusion `polygon_geofence` tables and binds `config`.
     *
     * @param config Configuration node controlling whether the GCJ-02 shift is applied.
     */
    explicit china_service(const config::china_config& config) noexcept;

    /**
     * @brief Logs shift configuration and activates the component lifecycle.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status init() noexcept;
    /**
     * @brief Marks the component suspended (stateless; `to_consumer()` remains usable).
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Marks the component active again after `suspend()`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Marks the component stopped during service teardown.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Tests whether `wgs84` falls inside mainland China (inside an inclusion box and outside all exclusions).
     *
     * Thread-safe and reentrant after construction.
     *
     * @param wgs84 Raw WGS-84 latitude/longitude pair to test.
     * @return `true` when `wgs84` lies within the mainland-China GCJ-02 jurisdiction; `false` otherwise.
     */
    bool inside_china(const data::geo_position& wgs84) const noexcept;

    /**
     * @brief Converts `wgs84` to GCJ-02 when `china_config::enabled` and `inside_china(wgs84)` hold.
     *
     * Thread-safe and reentrant. Invoked by `ubx_stream` and `nmea_stream` prior to `store::publish()`.
     *
     * @param wgs84 Raw WGS-84 coordinates reported by the GNSS receiver.
     * @return `shifted` struct containing consumer coordinates and their `data::datum` tag.
     */
    shifted to_consumer(const data::geo_position& wgs84) const noexcept;

private:
    /** @brief 4-vertex rectangular Castle polygon geofence type. */
    using fence = castle::geodetic::polygon_geofence<double, 4U>;

    /** @brief Borrowed reference to the `service_graph` `china_config` node. */
    const config::china_config& config_;
    /** @brief Prebuilt inclusion rectangles covering mainland China. */
    castle::dsa::array<fence, region_count> regions_{};
    /** @brief Prebuilt exclusion rectangles (Taiwan, border regions) subtracted from `regions_`. */
    castle::dsa::array<fence, exclusion_count> exclusions_{};
};

} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_CHINA_SERVICE_HPP
