/**
 * @file location_service.hpp
 * @brief Root of the location service: one castle::patterns::object_graph owning every component.
 *
 * Declaration order of the graph = construction and init order = dependency order:
 *
 *   configs -> data store -> worker pool -> transport -> recorder -> china shift -> controller
 *   -> UBX/NMEA streams (per port) -> port receivers -> reset line -> gnss_hal
 *   -> logger, diagnostic, waypoint_list (features) -> tick source
 *
 * Power events walk the same graph through the composite returned by `objects()`:
 * suspend/shutdown in reverse order (consumers stop before producers, the tick stops first),
 * resume in declaration order (producers come back before consumers, the tick restarts last).
 * The tick walks every component's update hook with a static visitor.
 *
 * Usage (embedded Linux main, Android binder service, ...):
 * @code
 * auto service = gnss::components::location_service();
 * service.start();      // non-blocking: threads, ports, config sync, features
 * ...                   // host event loop / binder thread pool
 * service.shutdown();
 * @endcode
 */
#ifndef GNSS_COMPONENTS_LOCATION_SERVICE_HPP
#define GNSS_COMPONENTS_LOCATION_SERVICE_HPP

#include "gnss/common/signal_scope.hpp"
#include "gnss/config/service_config.hpp"
#include "gnss/core/visitors.hpp"
#include "gnss/data/store.hpp"
#include "gnss/ubx_hal/gnss_hal.hpp"
#include "gnss/ubx_hal/gnss_transport.hpp"
#include "gnss/ubx_hal/nmea_stream.hpp"
#include "gnss/ubx_hal/port_receiver.hpp"
#include "gnss/ubx_hal/recorder.hpp"
#include "gnss/ubx_hal/reset_line.hpp"
#include "gnss/ubx_hal/ubx_controller.hpp"
#include "gnss/ubx_hal/ubx_stream.hpp"
#include "gnss/platform/tick_source.hpp"
#include "gnss/platform/worker_pool.hpp"
#include "gnss/service/china_service.hpp"
#include "gnss/service/diagnostic.hpp"
#include "gnss/service/location_logger.hpp"
#include "gnss/service/remote_config.hpp"
#include "gnss/service/statistic.hpp"
#include "gnss/service/waypoint_list.hpp"

#include "castle/core/status.hpp"
#include "castle/patterns/object_graph.hpp"
#include "castle/sync/atomic.hpp"

#include <stdint.h>

namespace gnss
{
namespace components
{

namespace dp = castle::patterns;

/**
 * @brief Static 29-node dependency-injected `castle::patterns::object_graph` owning the entire service.
 *
 * Allocates all configuration structs, the wait-free data store, thread pools, u-blox HAL streams
 * and receivers, service features, and the 10 ms tick source inline with zero heap allocation.
 * Compile-time `object_graph` traits verify topological ordering of `init_with<>`, `uses<>`, and
 * single-owner `owns<>` edges.
 */
using service_graph = dp::object_graph<
    // Configuration (plain structs, production defaults, overridable before start()).
    config::transport_config,
    config::controller_config,
    config::recovery_config,
    config::diagnostic_config,
    config::statistic_config,
    config::waypoint_list_config,
    config::china_config,
    config::logger_config,
    config::remote_config_config,
    // Infrastructure.
    data::store,
    platform::worker_pool,
    // Hardware adaptation layer.
    dp::object<hal::gnss_transport, dp::init_with<config::transport_config>>,
    dp::object<hal::recorder, dp::init_with<config::transport_config>>,
    dp::object<service::china_service, dp::init_with<config::china_config>>,
    dp::object<hal::ubx_controller, dp::init_with<config::controller_config>, dp::uses<hal::gnss_transport>>,
    dp::object<hal::ubx_stream<0U>, dp::uses<data::store, service::china_service, hal::ubx_controller>>,
    dp::object<hal::nmea_stream<0U>, dp::uses<data::store, service::china_service>>,
    dp::object<hal::ubx_stream<1U>, dp::uses<data::store, service::china_service, hal::ubx_controller>>,
    dp::object<hal::nmea_stream<1U>, dp::uses<data::store, service::china_service>>,
    dp::object<hal::port_receiver<0U>, dp::uses<hal::gnss_transport, hal::recorder>,
               dp::owns<hal::ubx_stream<0U>, hal::nmea_stream<0U>>>,
    dp::object<hal::port_receiver<1U>, dp::uses<hal::gnss_transport, hal::recorder>,
               dp::owns<hal::ubx_stream<1U>, hal::nmea_stream<1U>>>,
    dp::object<hal::reset_line, dp::init_with<config::recovery_config>>,
    dp::object<hal::gnss_hal,
               dp::init_with<config::recovery_config>,
               dp::uses<data::store, hal::gnss_transport, hal::recorder>,
               dp::owns<hal::ubx_controller, hal::port_receiver<0U>, hal::port_receiver<1U>, hal::reset_line>>,
    // Service-layer features.
    dp::object<service::location_logger, dp::init_with<config::logger_config>, dp::uses<data::store>>,
    dp::object<service::diagnostic, dp::init_with<config::diagnostic_config>,
               dp::uses<data::store, platform::worker_pool, hal::gnss_hal>>,
    dp::object<service::waypoint_list, dp::init_with<config::waypoint_list_config>,
               dp::uses<data::store, platform::worker_pool>>,
    dp::object<service::statistic, dp::init_with<config::statistic_config>, dp::uses<data::store>>,
    dp::object<service::remote_config, dp::init_with<config::remote_config_config>,
               dp::uses<data::store, hal::gnss_hal>>,
    // Time base: last, so it starts after and stops before everything it drives.
    platform::tick_source>;

/**
 * @brief Top-level facade managing construction, signal isolation, startup, and power transitions
 *        of `service_graph`.
 *
 * Host applications instantiate a single `location_service` (typically in `.bss` via
 * `castle::memory::static_storage`), optionally customize `get<config::*>()` nodes, call `start()`,
 * forward system power events (`suspend()` / `resume()`), and invoke `shutdown()` before exit.
 */
class location_service
{
public:
    /**
     * @brief Constructs all 29 `service_graph` nodes with asynchronous POSIX signals masked on
     *        spawned worker threads, then restores the calling thread's signal mask.
     */
    location_service() noexcept;
    /**
     * @brief Ensures `shutdown()` has completed before member subobjects are destroyed in reverse graph order.
     */
    ~location_service();

    location_service(const location_service&) = delete;
    location_service& operator=(const location_service&) = delete;

    /**
     * @brief Wires the 10 ms tick callback, initializes all `service_graph` nodes in forward
     *        topological order, and transitions the service to `power_state::active` (non-blocking).
     *
     * @return `castle::status::ok` on success, `castle::status::invalid_state` if called more than
     *         once, or the first component initialization error encountered.
     */
    castle::status start() noexcept;

    /**
     * @brief Transitions the service from `active` to `suspended`, walking components in reverse
     *        graph order (stopping the tick first, flushing features, and closing UART ports).
     *
     * @return `castle::status::ok` on success, `castle::status::invalid_state` if not currently
     *         `active`, or the first component suspend error.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Transitions the service from `suspended` back to `active`, walking components in
     *        forward graph order (reopening UARTs and restarting config sync before resuming ticks).
     *
     * @return `castle::status::ok` on success, `castle::status::invalid_state` if not currently
     *         `suspended`, or the first component resume error.
     */
    castle::status resume() noexcept;
    /**
     * @brief Permanently stops all components in reverse graph order and runs `graph_.deinit()`.
     *
     * Idempotent: subsequent calls (including from `~location_service()`) return `ok` immediately.
     *
     * @return `castle::status::ok` on clean shutdown, or the first error reported during teardown.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Provides compile-time typed access to any node inside `service_graph`.
     *
     * Used to override `config::*` structs prior to `start()`, attach external observers or read
     * snapshots from `data::store`, query `service::waypoint_list` / `service::statistic`, or issue
     * runtime commands to `hal::gnss_hal`.
     *
     * @tparam T Exact type of a node declared in `service_graph`.
     * @return Mutable reference to the unique `T` instance owned by `graph_`.
     */
    template <typename T>
    T& get() noexcept
    {
        return graph_.get<T>();
    }

    /**
     * @brief Queries the top-level power state of the service (`created`, `active`, `suspended`, `stopped`).
     *
     * @return Current `core::power_state` of `location_service`.
     */
    core::power_state state() const noexcept;

private:
    /**
     * @brief Applies `core::power_visitor{event}` across `graph_` (forward on `resume`, reverse otherwise).
     *
     * @param event Power lifecycle event to broadcast.
     * @return `castle::status::ok` or the first non-ok status returned by a component.
     */
    castle::status walk(core::power_event event) noexcept;
    /**
     * @brief Callback invoked on the `gnss_tick` thread every 10 ms; runs `core::update_visitor` across `graph_`.
     *
     * @param context Monotonic timestamp, delta, and cumulative tick count for this expiration.
     */
    void on_tick(const core::tick_context& context) noexcept;

    // Must stay the first member: active while graph_ creates its threads.
    /** @brief RAII guard blocking async POSIX signals while `graph_` constructors spawn threads; MUST remain first member. */
    async_signal_block signal_block_{};
    /** @brief Statically allocated 29-node object graph owning all configs, pools, HAL, and features. */
    service_graph graph_{};
    /** @brief Atomic top-level lifecycle state machine gating `start()`, `suspend()`, `resume()`, and `shutdown()`. */
    core::lifecycle lifecycle_{};
};

} // namespace components
} // namespace gnss

#endif // GNSS_COMPONENTS_LOCATION_SERVICE_HPP
