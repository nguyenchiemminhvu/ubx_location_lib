/**
 * @file waypoint_list.cpp
 * @brief Implementation of `service::waypoint_list` geodesic pearl filtering, ring queries, and CSV flush.
 */
#include "gnss/service/waypoint_list.hpp"

#include "castle/utility/string_builder.hpp"
#include "castle_ext/geodetic/distance.hpp"
#include "castle_ext/io/file/file.hpp"

namespace gnss
{
namespace service
{

namespace
{

/** @brief Log and feature-thread name tag for the waypoint list. */
constexpr const char* tag = "waypoint_list";
/** @brief Maximum wait duration for an in-flight worker CSV write to finish during `persist_now()`. */
constexpr gnss::milliseconds busy_timeout{2000};

/**
 * @brief Appends zero-padded `"hh:mm:ss"` UTC time-of-day fields to `line`.
 *
 * @tparam Builder String builder type supporting `append()`.
 * @param[in,out] line Destination CSV line builder.
 * @param utc Broken-down UTC timestamp.
 */
template <typename Builder>
void append_clock(Builder& line, const data::utc_timestamp& utc) noexcept
{
    const castle::dsa::array<uint32_t, 3U> fields{uint32_t{utc.hour}, uint32_t{utc.minute}, uint32_t{utc.second}};
    for (castle::size_type i = 0U; i < 3U; ++i)
    {
        if (i != 0U)
        {
            line.append(':');
        }
        if (fields[i] < 10U)
        {
            line.append('0');
        }
        line.append(fields[i]);
    }
}

/**
 * @brief Computes the shortest angular turn magnitude between two compass headings in `[0, 180]` degrees.
 *
 * @param from_deg Initial heading in degrees.
 * @param to_deg Subsequent heading in degrees.
 * @return Shortest absolute angular difference in degrees (`[0.0, 180.0]`).
 */
double heading_change(double from_deg, double to_deg) noexcept
{
    double delta = to_deg - from_deg;
    // Wrap signed heading difference across the 0/360 degree seam into [-180, +180].
    while (delta > 180.0)
    {
        delta -= 360.0;
    }
    while (delta < -180.0)
    {
        delta += 360.0;
    }
    return (delta < 0.0) ? -delta : delta;
}

/**
 * @brief Converts a `data::geo_position` into a `castle::geodetic::geo_point<double>` (`lat`, `lon` in degrees).
 *
 * @param position Geodetic position with strong `geo_degrees` units.
 * @return Plain double-precision Castle geodetic point.
 */
castle::geodetic::geo_point<double> to_point(const data::geo_position& position) noexcept
{
    return castle::geodetic::geo_point<double>(position.latitude.value(), position.longitude.value());
}

} // namespace

/**
 * @details Initializes the `feature` base with tag `"waypoint_list"` and binds `config_` and `workers_`.
 */
waypoint_list::waypoint_list(const config::waypoint_list_config& config, data::store& store,
                             platform::worker_pool& workers) noexcept
    : feature(store, tag)
    , config_(config)
    , workers_(workers)
{
}

/**
 * @brief Subscribes to `data::location` on `source_port` and activates the feature (or disables its thread).
 *
 * @return `castle::status::ok` on success, or attachment/thread startup error.
 */
castle::status waypoint_list::init() noexcept
{
    if (!config_.enabled)
    {
        return init_disabled();
    }
    const port_index source_port = (config_.source_port < max_ports) ? config_.source_port : control_port;
    subscribe_port<data::location>(source_port);
    log::info(tag, "port ", source_port, ": pearl every ", config_.min_distance.value(), " m",
              (config_.min_heading_change.value() > 0.0) ? " or heading change" : "", ", capacity ", capacity,
              config_.persist_file.empty() ? ", not persisted" : ", persisted to ", config_.persist_file);
    return attach();
}

/**
 * @details Advances `next_persist_tick_` by `persist_period_ticks` and posts `persist_async()` to the feature queue.
 */
void waypoint_list::update(core::tick_count ticks) noexcept
{
    if (!config_.enabled || (config_.persist_period_ticks == 0U) || (ticks.value < next_persist_tick_) || !active())
    {
        return;
    }
    next_persist_tick_ = ticks.value + config_.persist_period_ticks;
    static_cast<void>(post([this]() noexcept { persist_async(); }));
}

/**
 * @brief Returns the total number of pearls recorded since start (`0U` when disabled).
 *
 * @return Relaxed atomic sequence count.
 */
uint32_t waypoint_list::recorded() const noexcept
{
    if (!config_.enabled)
    {
        return 0U;
    }
    return recorded_.load(castle::memory_order_relaxed);
}

/**
 * @brief Returns the current number of pearls stored in `chain_` (`0 .. capacity`).
 *
 * @return Ring-buffer occupancy read under `chain_lock_`.
 */
castle::size_type waypoint_list::count() const noexcept
{
    if (!config_.enabled)
    {
        return 0U;
    }
    castle::sync::scoped_lock guard(chain_lock_);
    return chain_.size();
}

/**
 * @details Peeks `chain_` from back to front under `chain_lock_` so `out[0]` receives the newest waypoint.
 */
castle::status waypoint_list::get_latest_waypoints(waypoint* out,
                                                   castle::size_type max_count,
                                                   castle::size_type& count_out) const noexcept
{
    count_out = 0U;
    if ((out == nullptr) && (max_count != 0U))
    {
        return castle::status::invalid_argument;
    }
    if (!config_.enabled)
    {
        return castle::status::ok;
    }
    store_.record_request(data::resource_id::waypoint_get_latest);
    if ((out == nullptr) || (max_count == 0U))
    {
        return castle::status::ok;
    }
    castle::sync::scoped_lock guard(chain_lock_);
    const castle::size_type avail = chain_.size();
    const castle::size_type take = (max_count < avail) ? max_count : avail;
    for (castle::size_type i = 0U; i < take; ++i)
    {
        static_cast<void>(chain_.peek(avail - 1U - i, out[i]));
    }
    count_out = take;
    return castle::status::ok;
}

/**
 * @brief Dispatches `on_location_updated()` when `source_port`'s `data::location` slot updated.
 *
 * @param changes Coalesced update bitmask batch.
 */
void waypoint_list::on_updates(const update_set& changes) noexcept
{
    if (!config_.enabled)
    {
        return;
    }
    const port_index source_port = (config_.source_port < max_ports) ? config_.source_port : control_port;
    if (changes.contains<data::location>(source_port))
    {
        on_location_updated();
    }
}

/**
 * @brief Evaluates WGS-84 distance and heading change from the previous pearl and records qualifying fixes.
 */
void waypoint_list::on_location_updated() noexcept
{
    const port_index source_port = (config_.source_port < max_ports) ? config_.source_port : control_port;
    const data::snapshot<data::location> fix = store_.get_snapshot<data::location>(source_port);
    if (!fix || !fix->valid)
    {
        return;
    }

    waypoint candidate{};
    candidate.received_at = fix->received_at;
    candidate.utc = fix->utc;
    candidate.wgs84 = fix->wgs84;
    candidate.position = fix->position;
    candidate.coordinate_datum = fix->coordinate_datum;
    candidate.speed = fix->ground_speed;
    candidate.heading = fix->heading_of_motion;

    waypoint last{};
    bool has_last = false;
    {
        castle::sync::scoped_lock guard(chain_lock_);
        if (!chain_.empty())
        {
            last = chain_.back();
            has_last = true;
        }
    }

    if (has_last)
    {
        // Geodesics on the receiver's WGS-84 solution: GCJ-02 is an obfuscated grid.
        castle::geodetic::vincenty_result<double> geodesic{};
        double distance_m = 0.0;
        if (castle::geodetic::vincenty_inverse(to_point(last.wgs84), to_point(candidate.wgs84), geodesic)
            == castle::status::ok)
        {
            distance_m = geodesic.distance;
        }
        else
        {
            // Vincenty inverse can fail to converge for nearly antipodal points; fall back to spherical Haversine.
            distance_m = castle::geodetic::haversine_distance(to_point(last.wgs84), to_point(candidate.wgs84));
        }
        const double turn_deg = heading_change(last.heading.value(), candidate.heading.value());
        if (!should_store(data::meters(distance_m), data::degrees(turn_deg)))
        {
            return;
        }
        candidate.distance = data::meters(distance_m);
    }

    candidate.sequence = recorded_.fetch_add(1U, castle::memory_order_relaxed) + 1U;
    castle::size_type stored = 0U;
    {
        castle::sync::scoped_lock guard(chain_lock_);
        // `force_push` overwrites the oldest pearl in O(1) once `chain_` reaches `capacity`.
        static_cast<void>(chain_.force_push(candidate));
        stored = chain_.size();
    }
    dirty_ = true;
    castle::string_builder<128U> text;
    text.append("pearl #").append(candidate.sequence);
    text.append(" lat=").append(candidate.position.latitude.value(), 7U);
    text.append(" lon=").append(candidate.position.longitude.value(), 7U);
    text.append(" +").append(candidate.distance.value(), 1U).append(" m (").append(stored);
    text.append('/').append(capacity).append(')');
    log::info(tag, text);
}

/** @brief Synchronously flushes dirty pearls to CSV when entering `suspended`. */
void waypoint_list::on_suspend() noexcept
{
    persist_now();
}

/** @brief Synchronously flushes dirty pearls to CSV before shutting down. */
void waypoint_list::on_shutdown() noexcept
{
    persist_now();
}

/**
 * @brief Decides whether a fix moved far enough (`>= min_distance`) or turned sharply enough to become a pearl.
 *
 * @param distance Geodesic WGS-84 distance from the previous pearl [m].
 * @param heading_change_deg Shortest heading change from the previous pearl [deg].
 * @return `true` if the candidate fix should be stored; `false` otherwise.
 */
bool waypoint_list::should_store(data::meters distance, data::degrees heading_change_deg) const noexcept
{
    if (distance >= config_.min_distance)
    {
        return true;
    }
    return (config_.min_heading_change.value() > 0.0) && (heading_change_deg >= config_.min_heading_change)
        && (distance >= config_.min_turn_distance);
}

/**
 * @brief Copies `chain_` in chronological order into `persist_buffer_` and clears `dirty_`.
 *
 * @return `true` if dirty pearls exist and `persist_file` is configured; `false` otherwise.
 */
bool waypoint_list::snapshot_for_persist() noexcept
{
    if (!dirty_ || config_.persist_file.empty())
    {
        return false;
    }
    persist_count_ = 0U;
    {
        castle::sync::scoped_lock guard(chain_lock_);
        for (castle::size_type i = 0U; i < chain_.size(); ++i)
        {
            if (chain_.peek(i, persist_buffer_[persist_count_]))
            {
                ++persist_count_;
            }
        }
    }
    dirty_ = false;
    return true;
}

/**
 * @brief Acquires `persist_busy_`, snapshots `chain_`, and submits `write_file()` onto `workers_`.
 */
void waypoint_list::persist_async() noexcept
{
    // `persist_busy_` acts as a lock-free binary token transferring ownership of `persist_buffer_`
    // from this feature thread to the `worker_pool` writer job until `write_file()` finishes.
    if (persist_busy_.exchange(true, castle::memory_order_acq_rel))
    {
        return;   // previous job still writing; the next period will catch up
    }
    if (!snapshot_for_persist())
    {
        persist_busy_.store(false, castle::memory_order_release);
        return;
    }
    const castle::status submitted = workers_.submit([this]() noexcept
    {
        write_file();
        persist_busy_.store(false, castle::memory_order_release);
    });
    if (submitted != castle::status::ok)
    {
        dirty_ = true;
        persist_busy_.store(false, castle::memory_order_release);
    }
}

/**
 * @brief Waits for any running async CSV write to finish, then flushes dirty pearls synchronously on this thread.
 */
void waypoint_list::persist_now() noexcept
{
    // Wait for an in-flight job, then write synchronously on this thread.
    const bool acquired = castle::sync::wait_until([this]() noexcept
    {
        bool expected = false;
        return persist_busy_.compare_exchange_strong(expected, true, castle::memory_order_acq_rel,
                                                     castle::memory_order_acquire);
    }, busy_timeout);
    if (!acquired)
    {
        log::warning(tag, "persistence job still busy, skipping flush");
        return;
    }
    if (snapshot_for_persist())
    {
        write_file();
    }
    persist_busy_.store(false, castle::memory_order_release);
}

/**
 * @brief Writes `persist_buffer_[0 .. persist_count_ - 1]` to `config_.persist_file` in CSV format.
 */
void waypoint_list::write_file() noexcept
{
    castle::io::file::basic_file file;
    int error = 0;
    const castle::io::file::file_config settings(config_.persist_file.c_str(), false, true, true, true);
    if (file.open(settings, &error) != castle::status::ok)
    {
        log::warning(tag, "cannot write ", config_.persist_file, " (errno ", error, ")");
        return;
    }
    castle::string_builder<160U> line;
    line.build("sequence,monotonic_ms,utc_time,latitude,longitude,datum,wgs84_latitude,wgs84_longitude,"
               "speed_mps,heading_deg,distance_m\n");
    castle::size_type written = 0U;
    castle::status result = file.write_all(line.c_str(), line.size(), written);
    for (castle::size_type i = 0U; (i < persist_count_) && (result == castle::status::ok); ++i)
    {
        const waypoint& item = persist_buffer_[i];
        line.clear();
        line.append(item.sequence).append(',').append(item.received_at.count()).append(',');
        append_clock(line, item.utc);
        line.append(',');
        line.append(item.position.latitude.value(), 7U).append(',').append(item.position.longitude.value(), 7U);
        line.append(',').append(data::to_string(item.coordinate_datum)).append(',');
        line.append(item.wgs84.latitude.value(), 7U).append(',').append(item.wgs84.longitude.value(), 7U);
        line.append(',').append(item.speed.value(), 2U).append(',').append(item.heading.value(), 1U);
        line.append(',').append(item.distance.value(), 1U).append('\n');
        result = file.write_all(line.c_str(), line.size(), written);
    }
    static_cast<void>(file.close());
    if (result != castle::status::ok)
    {
        log::warning(tag, "write to ", config_.persist_file, " failed: ", log::to_string(result));
        return;
    }
    log::debug(tag, persist_count_, " pearls persisted to ", config_.persist_file);
}

} // namespace service
} // namespace gnss
