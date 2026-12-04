/**
 * @file store.hpp
 * @brief Central data store: per-port `castle_ext::data::data_pool`s plus a global status pool.
 *
 * Receiver stream outputs (`location`, `satellites`, `dop`, `timing`, `attitude`, `dead_reckoning`,
 * `dead_reckoning_input`, `raw_measurements`, `rxm_tm`, `monitor`, `security`, `nmea_data`) live in
 * one `port_pool_type` per UART port (`0 .. max_ports - 1`), so simultaneous or staggered frames on
 * UART1 and UART2 never overwrite each other's snapshots, clobber merged state, or wake consumers
 * subscribed only to another port. Receiver/service-wide records (`datum_info`, `hal_status`,
 * `receiver_info`, `diagnostic_status`) live in `global_pool_type`.
 *
 * Publications are serialized per pool; readers never lock: snapshots are wait-free.
 * Observers are notified synchronously inside publish() and must return quickly.
 */
#ifndef GNSS_DATA_STORE_HPP
#define GNSS_DATA_STORE_HPP

#include "gnss/data/types.hpp"

#include "castle/core/status.hpp"
#include "castle/core/traits.hpp"
#include "castle/dsa/array.hpp"
#include "castle/sync/sync.hpp"
#include "castle_ext/data/data_pool.hpp"

namespace gnss
{
namespace data
{

/** @brief Maximum observers attached to the store (features, IPC bridges, ...). */
static constexpr castle::size_type max_observers = 10U;

namespace detail
{

/**
 * @brief Compile-time type list offering pack-membership queries (`contains<T>`) with `cv` stripped.
 *
 * @tparam Ts Listed value types belonging to a pool category.
 */
template <typename... Ts>
struct type_list
{
    /** @brief Evaluates to `true_type` when `T` (ignoring `cv`) belongs to `Ts...`. */
    template <typename T>
    using contains = castle::meta::pack_contains<castle::meta::remove_cv_t<T>, Ts...>;
};

/** @brief List of the 12 stream value types scoped per receiver UART port. */
using port_value_types = type_list<
    location,
    satellites,
    dop,
    timing,
    attitude,
    dead_reckoning,
    dead_reckoning_input,
    raw_measurements,
    rxm_tm,
    monitor,
    security,
    nmea_data>;

/** @brief List of the 4 status/metadata value types shared globally across the service. */
using global_value_types = type_list<
    datum_info,
    hal_status,
    receiver_info,
    diagnostic_status>;

} // namespace detail

/** @brief Evaluates to `true_type` when `T` (ignoring `cv`) belongs to `port_value_types`. */
template <typename T>
using is_port_value = detail::port_value_types::contains<T>;

/** @brief Evaluates to `true_type` when `T` (ignoring `cv`) belongs to `global_value_types`. */
template <typename T>
using is_global_value = detail::global_value_types::contains<T>;

/**
 * @brief Wait-free multi-reader `data_pool` instantiated once per UART port (`0 .. max_ports - 1`).
 *
 * Each `data_slot<T, MaxReaders>` allocates `MaxReaders + 2` static buffers so `MaxReaders`
 * concurrent consumer snapshots never block a producer publishing the next epoch.
 */
using port_pool_type = castle_ext::data::data_pool<
    max_observers,
    castle_ext::data::data_slot<location, 4U>,
    castle_ext::data::data_slot<satellites, 2U>,
    castle_ext::data::data_slot<dop, 2U>,
    castle_ext::data::data_slot<timing, 2U>,
    castle_ext::data::data_slot<attitude, 2U>,
    castle_ext::data::data_slot<dead_reckoning, 2U>,
    castle_ext::data::data_slot<dead_reckoning_input, 2U>,
    castle_ext::data::data_slot<raw_measurements, 2U>,
    castle_ext::data::data_slot<rxm_tm, 2U>,
    castle_ext::data::data_slot<monitor, 2U>,
    castle_ext::data::data_slot<security, 2U>,
    castle_ext::data::data_slot<nmea_data, 2U>>;

/** @brief Wait-free multi-reader `data_pool` holding receiver-wide and service-wide status records. */
using global_pool_type = castle_ext::data::data_pool<
    max_observers,
    castle_ext::data::data_slot<datum_info, 2U>,
    castle_ext::data::data_slot<hal_status, 3U>,
    castle_ext::data::data_slot<receiver_info, 2U>,
    castle_ext::data::data_slot<diagnostic_status, 2U>>;

/** @brief RAII zero-copy read handle pinning one `data_slot` buffer until destruction. */
template <typename T>
using snapshot = castle_ext::data::snapshot<T>;

namespace detail
{

/**
 * @brief Maps each published data-store struct `T` to its `resource_id` request-accounting counter.
 *
 * @tparam T Store value type (`is_port_value<T>` or `is_global_value<T>`).
 */
template <typename T>
struct slot_resource;

/** @cond INTERNAL */
template <> struct slot_resource<location> { static constexpr resource_id value = resource_id::store_location; };
template <> struct slot_resource<satellites> { static constexpr resource_id value = resource_id::store_satellites; };
template <> struct slot_resource<dop> { static constexpr resource_id value = resource_id::store_dop; };
template <> struct slot_resource<timing> { static constexpr resource_id value = resource_id::store_timing; };
template <> struct slot_resource<attitude> { static constexpr resource_id value = resource_id::store_attitude; };
template <> struct slot_resource<dead_reckoning> { static constexpr resource_id value = resource_id::store_dead_reckoning; };
template <> struct slot_resource<dead_reckoning_input> { static constexpr resource_id value = resource_id::store_dead_reckoning_input; };
template <> struct slot_resource<raw_measurements> { static constexpr resource_id value = resource_id::store_raw_measurements; };
template <> struct slot_resource<rxm_tm> { static constexpr resource_id value = resource_id::store_rxm_tm; };
template <> struct slot_resource<monitor> { static constexpr resource_id value = resource_id::store_monitor; };
template <> struct slot_resource<security> { static constexpr resource_id value = resource_id::store_security; };
template <> struct slot_resource<datum_info> { static constexpr resource_id value = resource_id::store_datum_info; };
template <> struct slot_resource<nmea_data> { static constexpr resource_id value = resource_id::store_nmea_data; };
template <> struct slot_resource<hal_status> { static constexpr resource_id value = resource_id::store_hal_status; };
template <> struct slot_resource<receiver_info> { static constexpr resource_id value = resource_id::store_receiver_info; };
template <> struct slot_resource<diagnostic_status> { static constexpr resource_id value = resource_id::store_diagnostic_status; };
/** @endcond */

} // namespace detail

/** @brief Aggregated update notification across per-port stream pools and the global status pool. */
struct update_batch
{
    /** @brief Bitmask update-set type for a single UART port's `port_pool_type`. */
    using port_set_type = port_pool_type::update_set_type;
    /** @brief Bitmask update-set type for the service-wide `global_pool_type`. */
    using global_set_type = global_pool_type::update_set_type;

    /** @brief Per-port bitmasks of stream types updated since the previous consumer drain. */
    castle::dsa::array<port_set_type, max_ports> ports{};
    /** @brief Bitmask of global status/metadata types updated since the previous consumer drain. */
    global_set_type global{};

    /**
     * @brief Tests whether neither any per-port set nor the global set has pending update bits.
     *
     * @return `true` if no slot across any pool is marked updated; `false` otherwise.
     */
    bool empty() const noexcept
    {
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            if (!ports[idx].empty())
            {
                return false;
            }
        }
        return global.empty();
    }

    /** @brief Returns whether per-port stream type `T` updated on `port_idx`. */
    template <typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, bool>
    contains(port_index port_idx) const noexcept
    {
        return (port_idx < max_ports) && ports[port_idx].template contains<T>();
    }

    /** @brief Returns whether per-port stream type `T` updated on compile-time `Port`. */
    template <port_index Port, typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, bool>
    contains_port() const noexcept
    {
        static_assert(Port < max_ports, "port index out of range");
        return ports[Port].template contains<T>();
    }

    /** @brief Returns whether per-port stream type `T` updated on any UART port. */
    template <typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, bool>
    contains_any_port() const noexcept
    {
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            if (ports[idx].template contains<T>())
            {
                return true;
            }
        }
        return false;
    }

    /** @brief Returns whether global type `T` (`hal_status`, `diagnostic_status`, ...) updated. */
    template <typename T>
    castle::meta::enable_if_t<is_global_value<T>::value, bool>
    contains() const noexcept
    {
        return global.template contains<T>();
    }

    /**
     * @brief Returns the raw `port_set_type` bitmask for UART port `port_idx`.
     *
     * @param port_idx Valid port index (`0 .. max_ports - 1`).
     * @return Const reference to `ports[port_idx]`.
     */
    const port_set_type& on_port(port_index port_idx) const noexcept
    {
        return ports[port_idx];
    }
};

/**
 * @brief Thread-safe central publish/subscribe data store with wait-free multi-reader snapshots.
 *
 * Concurrency guarantees:
 * - `publish()` and observer registration/removal are serialized per pool via yielding mutexes
 *   (`port_locks_[Port]` and `global_lock_`), isolating Port 0 from Port 1.
 * - `get_snapshot()` and `get_snapshot_untracked()` are completely lock-free and wait-free;
 *   consumers never block UART receive threads or each other.
 * - Every `get_snapshot()` increments a relaxed atomic request counter for `service::statistic`;
 *   `statistic` itself uses `get_snapshot_untracked()` to avoid skewing top-k telemetry.
 */
class store
{
public:
    /** @brief Bitmask of updated slot types within a single port pool. */
    using port_update_set_type = port_pool_type::update_set_type;
    /** @brief Observer interface attached to a single port pool. */
    using port_observer_type = port_pool_type::observer_type;
    /** @brief Lock-free coalescing bitmask inbox paired with a port pool. */
    using port_inbox_type = port_pool_type::inbox_type;
    /** @brief Per-type callback dispatcher implementing `port_observer_type`. */
    using port_dispatcher_type = port_pool_type::dispatcher_type;

    /** @brief Bitmask of updated slot types within the global pool. */
    using global_update_set_type = global_pool_type::update_set_type;
    /** @brief Observer interface attached to the global pool. */
    using global_observer_type = global_pool_type::observer_type;
    /** @brief Lock-free coalescing bitmask inbox paired with the global pool. */
    using global_inbox_type = global_pool_type::inbox_type;
    /** @brief Per-type callback dispatcher implementing `global_observer_type`. */
    using global_dispatcher_type = global_pool_type::dispatcher_type;

    /** @brief Combined multi-port + global update batch delivered to `service::feature` subclasses. */
    using update_set_type = update_batch;
    /** @brief Default observer alias (`port_observer_type`). */
    using observer_type = port_observer_type;
    /** @brief Default inbox alias (`port_inbox_type`). */
    using inbox_type = port_inbox_type;
    /** @brief Default dispatcher alias (`port_dispatcher_type`). */
    using dispatcher_type = port_dispatcher_type;

    /** @brief Zero-initializes all pools and resets atomic resource request counters. */
    store() noexcept
    {
        for (castle::atomic<uint32_t>& counter : requests_)
        {
            counter.store(0U, castle::memory_order_relaxed);
        }
    }
    store(const store&) = delete;
    store& operator=(const store&) = delete;

    /** @brief Registers an observer on one UART port's stream pool; call during initialization. */
    bool add_port_observer(port_index port_idx, port_observer_type* observer) noexcept
    {
        if (port_idx >= max_ports)
        {
            return false;
        }
        castle::sync::scoped_lock guard(port_locks_[port_idx]);
        return port_pools_[port_idx].add_observer(observer);
    }

    /**
     * @brief Unregisters a previously added observer from `port_idx`'s stream pool.
     *
     * @param port_idx Target UART port index (`0 .. max_ports - 1`).
     * @param observer Pointer to the observer to detach.
     * @return `true` if `observer` was found and removed; `false` otherwise.
     */
    bool remove_port_observer(port_index port_idx, port_observer_type* observer) noexcept
    {
        if (port_idx >= max_ports)
        {
            return false;
        }
        castle::sync::scoped_lock guard(port_locks_[port_idx]);
        return port_pools_[port_idx].remove_observer(observer);
    }

    /** @brief Registers an observer on the global status pool; call during initialization. */
    bool add_global_observer(global_observer_type* observer) noexcept
    {
        castle::sync::scoped_lock guard(global_lock_);
        return global_pool_.add_observer(observer);
    }

    /**
     * @brief Unregisters a previously added observer from the global status pool.
     *
     * @param observer Pointer to the global observer to detach.
     * @return `true` if `observer` was found and removed; `false` otherwise.
     */
    bool remove_global_observer(global_observer_type* observer) noexcept
    {
        castle::sync::scoped_lock guard(global_lock_);
        return global_pool_.remove_observer(observer);
    }

    /** @brief Convenience overload registering a stream observer on `control_port` (`0`). */
    bool add_observer(port_observer_type* observer) noexcept
    {
        return add_port_observer(control_port, observer);
    }

    /**
     * @brief Convenience overload detaching a stream observer from `control_port` (`0`).
     *
     * @param observer Pointer to the observer to detach.
     * @return `true` if `observer` was found and removed; `false` otherwise.
     */
    bool remove_observer(port_observer_type* observer) noexcept
    {
        return remove_port_observer(control_port, observer);
    }

    /**
     * @brief Publishes a per-port stream value onto compile-time `Port` and notifies that port's observers.
     */
    template <port_index Port, typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, castle::status>
    publish(const T& value) noexcept
    {
        static_assert(Port < max_ports, "port index out of range");
        castle::sync::scoped_lock guard(port_locks_[Port]);
        const castle::status result = port_pools_[Port].publish(value);
        if (result != castle::status::ok)
        {
            dropped_.fetch_add(1U, castle::memory_order_relaxed);
        }
        return result;
    }

    /**
     * @brief Publishes a per-port stream value onto runtime `port_idx` and notifies that port's observers.
     */
    template <typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, castle::status>
    publish(port_index port_idx, const T& value) noexcept
    {
        if (port_idx >= max_ports)
        {
            return castle::status::invalid_argument;
        }
        castle::sync::scoped_lock guard(port_locks_[port_idx]);
        const castle::status result = port_pools_[port_idx].publish(value);
        if (result != castle::status::ok)
        {
            dropped_.fetch_add(1U, castle::memory_order_relaxed);
        }
        return result;
    }

    /**
     * @brief Publishes a global status/metadata value and notifies global observers.
     */
    template <typename T>
    castle::meta::enable_if_t<is_global_value<T>::value, castle::status>
    publish(const T& value) noexcept
    {
        castle::sync::scoped_lock guard(global_lock_);
        const castle::status result = global_pool_.publish(value);
        if (result != castle::status::ok)
        {
            dropped_.fetch_add(1U, castle::memory_order_relaxed);
        }
        return result;
    }

    /** @brief Zero-copy read of the latest per-port value on compile-time `Port`. */
    template <typename T, port_index Port>
    castle::meta::enable_if_t<is_port_value<T>::value, snapshot<T>>
    get_snapshot() const noexcept
    {
        static_assert(Port < max_ports, "port index out of range");
        record_request(detail::slot_resource<T>::value);
        return port_pools_[Port].template get_snapshot<T>();
    }

    /** @brief Zero-copy read of the latest per-port value on `port_idx` (defaults to `control_port`). */
    template <typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, snapshot<T>>
    get_snapshot(port_index port_idx = control_port) const noexcept
    {
        if (port_idx >= max_ports)
        {
            return snapshot<T>{};
        }
        record_request(detail::slot_resource<T>::value);
        return port_pools_[port_idx].template get_snapshot<T>();
    }

    /** @brief Zero-copy read of the latest global value. */
    template <typename T>
    castle::meta::enable_if_t<is_global_value<T>::value, snapshot<T>>
    get_snapshot() const noexcept
    {
        record_request(detail::slot_resource<T>::value);
        return global_pool_.template get_snapshot<T>();
    }

    /** @brief Observer-neutral per-port read on compile-time `Port` used by internal statistics. */
    template <typename T, port_index Port>
    castle::meta::enable_if_t<is_port_value<T>::value, snapshot<T>>
    get_snapshot_untracked() const noexcept
    {
        static_assert(Port < max_ports, "port index out of range");
        return port_pools_[Port].template get_snapshot<T>();
    }

    /** @brief Observer-neutral per-port read on `port_idx` used by internal statistics. */
    template <typename T>
    castle::meta::enable_if_t<is_port_value<T>::value, snapshot<T>>
    get_snapshot_untracked(port_index port_idx = control_port) const noexcept
    {
        if (port_idx >= max_ports)
        {
            return snapshot<T>{};
        }
        return port_pools_[port_idx].template get_snapshot<T>();
    }

    /** @brief Observer-neutral global read used by internal statistics. */
    template <typename T>
    castle::meta::enable_if_t<is_global_value<T>::value, snapshot<T>>
    get_snapshot_untracked() const noexcept
    {
        return global_pool_.template get_snapshot<T>();
    }

    /** @brief Wait-free API/resource request accounting for `service::statistic`. */
    void record_request(resource_id id, uint32_t count = 1U) const noexcept
    {
        const castle::size_type idx = static_cast<castle::size_type>(id);
        if ((idx < resource_count) && (count != 0U))
        {
            requests_[idx].fetch_add(count, castle::memory_order_relaxed);
        }
    }

    /**
     * @brief Reads the cumulative relaxed request count recorded for resource `id`.
     *
     * @param id Resource or API identifier to query.
     * @return Cumulative request count (`0U` if `id` is out of range).
     */
    uint32_t request_count(resource_id id) const noexcept
    {
        const castle::size_type idx = static_cast<castle::size_type>(id);
        return (idx < resource_count) ? requests_[idx].load(castle::memory_order_relaxed) : 0U;
    }

    /**
     * @brief Returns the cumulative count of failed `publish()` calls (e.g. reader slot exhaustion).
     *
     * @return Number of dropped publications across all pools since construction.
     */
    uint32_t dropped() const noexcept
    {
        return dropped_.load(castle::memory_order_relaxed);
    }

private:
    /** @brief Per-UART-port wait-free stream data pools. */
    castle::dsa::array<port_pool_type, max_ports> port_pools_{};
    /** @brief Global wait-free status and metadata data pool. */
    global_pool_type global_pool_{};
    /** @brief Per-port yielding mutexes serializing `publish()` and observer registration. */
    castle::dsa::array<castle::sync::mutex, max_ports> port_locks_{};
    /** @brief Yielding mutex serializing global `publish()` and global observer registration. */
    castle::sync::mutex global_lock_{};
    /** @brief Relaxed atomic counter of publications that could not acquire a free write slot. */
    castle::atomic<uint32_t> dropped_{0U};
    /** @brief Wait-free per-resource usage counters harvested by `service::statistic`. */
    mutable castle::dsa::array<castle::atomic<uint32_t>, resource_count> requests_{};
};

} // namespace data
} // namespace gnss

#endif // GNSS_DATA_STORE_HPP
