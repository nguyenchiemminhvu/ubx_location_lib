/**
 * @file location_service.cpp
 * @brief Implementation of the root `location_service` facade and `service_graph` lifecycle driver.
 */
#include "gnss/components/location_service.hpp"

#include "gnss/common/log.hpp"

namespace gnss
{
namespace components
{

namespace
{

/** @brief Log subsystem tag for top-level service lifecycle events. */
constexpr const char* tag = "service";

} // namespace

/**
 * @brief Restores the calling thread's POSIX signal mask once `graph_` has spawned all worker threads.
 */
location_service::location_service() noexcept
{
    // Every graph thread now exists and inherited the blocked mask; give the host its mask back.
    signal_block_.restore();
}

/**
 * @brief Guarantees `shutdown()` runs before `graph_` destroys its components in reverse order.
 */
location_service::~location_service()
{
    static_cast<void>(shutdown());
}

/**
 * @brief Binds the 10 ms `on_tick` visitor callback, initializes all 27 graph nodes, and activates lifecycle.
 *
 * @return `ok` on success, `invalid_state` if already started/stopped, or the failing component's status.
 */
castle::status location_service::start() noexcept
{
    if (lifecycle_.state() != core::power_state::created)
    {
        return castle::status::invalid_state;
    }
    log::info(tag, "starting (", static_cast<uint32_t>(service_graph::object_count), " graph objects)");
    graph_.get<platform::tick_source>().set_callback([this](const core::tick_context& context) noexcept
    {
        on_tick(context);
    });
    const castle::status result = graph_.init();
    if (result != castle::status::ok)
    {
        log::error(tag, "start failed: ", log::to_string(result));
        return result;
    }
    static_cast<void>(lifecycle_.activate());
    log::info(tag, "running");
    return castle::status::ok;
}

/**
 * @brief Suspends all active components in reverse dependency order (`tick_source` first, producers last).
 *
 * @return `ok` on success, `invalid_state` if not currently `active`, or the first suspend error.
 */
castle::status location_service::suspend() noexcept
{
    graph_.get<data::store>().record_request(data::resource_id::service_suspend);
    if (!lifecycle_.suspend())
    {
        return castle::status::invalid_state;
    }
    const castle::status result = walk(core::power_event::suspend);
    log::info(tag, "suspended (", log::to_string(result), ")");
    return result;
}

/**
 * @brief Resumes all suspended components in forward dependency order (producers first, `tick_source` last).
 *
 * @return `ok` on success, `invalid_state` if not currently `suspended`, or the first resume error.
 */
castle::status location_service::resume() noexcept
{
    graph_.get<data::store>().record_request(data::resource_id::service_resume);
    if (!lifecycle_.resume())
    {
        return castle::status::invalid_state;
    }
    const castle::status result = walk(core::power_event::resume);
    log::info(tag, "resumed (", log::to_string(result), ")");
    return result;
}

/**
 * @brief Stops all components in reverse dependency order and deinitializes `graph_` if initialized.
 *
 * @return `ok` on clean teardown (or if already stopped), or the first error encountered.
 */
castle::status location_service::shutdown() noexcept
{
    if (!lifecycle_.stop())
    {
        return castle::status::ok;
    }
    log::info(tag, "shutting down");
    castle::status result = walk(core::power_event::shutdown);
    if (graph_.is_initialized())
    {
        const castle::status released = graph_.deinit();
        result = (result == castle::status::ok) ? released : result;
    }
    log::info(tag, "stopped (", log::to_string(result), ")");
    return result;
}

/**
 * @brief Queries the atomic power state of `location_service`.
 *
 * @return Current `core::power_state`.
 */
core::power_state location_service::state() const noexcept
{
    return lifecycle_.state();
}

/**
 * @details Walks `graph_.objects()` forward on `resume` (bringing transport and HAL back before
 *          consumers and ticks) and in reverse order on `suspend` and `shutdown`.
 */
castle::status location_service::walk(core::power_event event) noexcept
{
    const core::power_visitor visitor{event};
    if (event == core::power_event::resume)
    {
        // Producers first: transport, receivers and HAL are back before the features and the tick.
        return graph_.objects().for_each_child(visitor);
    }
    // Consumers first: the tick stops, features flush, then the HAL and the ports go quiet.
    return graph_.objects().for_each_child(dp::reverse_order, visitor);
}

/**
 * @details Applies `core::update_visitor` across `graph_.objects()` on the `gnss_tick` thread.
 */
void location_service::on_tick(const core::tick_context& context) noexcept
{
    const core::update_visitor visitor{context};
    graph_.objects().for_each_child(visitor);
}

} // namespace components
} // namespace gnss
