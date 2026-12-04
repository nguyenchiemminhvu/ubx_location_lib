/**
 * @file visitors.hpp
 * @brief Static visitors applied to the service's object-graph composite.
 *
 * `power_visitor` delivers suspend/resume/shutdown to every component; `update_visitor`
 * delivers the periodic tick to every component exposing one of the supported update hooks.
 * Both are generic lambdas-in-a-struct resolved at compile time: no virtual dispatch, no
 * registration list to maintain. Adding a component to the graph is enough to wire it.
 */
#ifndef GNSS_CORE_VISITORS_HPP
#define GNSS_CORE_VISITORS_HPP

#include "gnss/core/component.hpp"

#include "castle/core/status.hpp"
#include "castle/core/traits.hpp"

#include <stdint.h>

namespace gnss
{
namespace core
{

/** @brief Values handed to the tick hooks for one tick-timer expiry. */
struct tick_context
{
    time_point now{};          /**< Steady-clock time of this expiry. */
    milliseconds delta{0};     /**< Time elapsed since the previous expiry. */
    tick_count ticks{};        /**< Cumulative number of expiries since start. */
};

namespace detail
{

/** @brief Primary template: `false_type` when `T::update(time_point)` is not well-formed. */
template <typename T, typename = void>
struct has_update_now : castle::meta::false_type
{
};

/** @brief Specialization: `true_type` when `T` exposes `update(time_point)`. */
template <typename T>
struct has_update_now<T, castle::meta::void_t<decltype(castle::meta::declval<T&>().update(castle::meta::declval<time_point>()))>>
    : castle::meta::true_type
{
};

/** @brief Primary template: `false_type` when `T::update(milliseconds)` is not well-formed. */
template <typename T, typename = void>
struct has_update_delta : castle::meta::false_type
{
};

/** @brief Specialization: `true_type` when `T` exposes `update(milliseconds)`. */
template <typename T>
struct has_update_delta<T, castle::meta::void_t<decltype(castle::meta::declval<T&>().update(castle::meta::declval<milliseconds>()))>>
    : castle::meta::true_type
{
};

/** @brief Primary template: `false_type` when `T::update(tick_count)` is not well-formed. */
template <typename T, typename = void>
struct has_update_ticks : castle::meta::false_type
{
};

/** @brief Specialization: `true_type` when `T` exposes `update(tick_count)`. */
template <typename T>
struct has_update_ticks<T, castle::meta::void_t<decltype(castle::meta::declval<T&>().update(castle::meta::declval<tick_count>()))>>
    : castle::meta::true_type
{
};

/** @brief Primary template: `false_type` when `T::update()` is not well-formed. */
template <typename T, typename = void>
struct has_update_void : castle::meta::false_type
{
};

/** @brief Specialization: `true_type` when `T` exposes zero-argument `update()`. */
template <typename T>
struct has_update_void<T, castle::meta::void_t<decltype(castle::meta::declval<T&>().update())>>
    : castle::meta::true_type
{
};

/** @brief Primary template: `false_type` when `T` lacks `suspend()`, `resume()`, or `shutdown()`. */
template <typename T, typename = void>
struct has_power_api : castle::meta::false_type
{
};

/** @brief Specialization: `true_type` when `T` implements `suspend()`, `resume()`, and `shutdown()`. */
template <typename T>
struct has_power_api<T, castle::meta::void_t<decltype(castle::meta::declval<T&>().suspend()),
                                             decltype(castle::meta::declval<T&>().resume()),
                                             decltype(castle::meta::declval<T&>().shutdown())>>
    : castle::meta::true_type
{
};

} // namespace detail

/**
 * @brief Compile-time composite visitor invoking a component's highest-priority `update(...)` overload.
 *
 * Overload resolution precedence (evaluated at compile time via `if constexpr`):
 *   1. `item.update(time_point)` — exact steady-clock instant
 *   2. `item.update(milliseconds)` — elapsed delta since previous tick
 *   3. `item.update(tick_count)` — cumulative tick index
 *   4. `item.update()` — parameterless periodic hook
 *
 * Non-component nodes and components without an `update` hook compile down to a zero-instruction no-op.
 */
struct update_visitor
{
    const tick_context& context; /**< Tick timing snapshot delivered to each visited component. */

    /**
     * @brief Visits a single `service_graph` node and invokes its matching `update` hook if any.
     *
     * @tparam T Concrete node type in `service_graph`.
     * @param item Reference to the visited graph node.
     */
    template <typename T>
    void operator()(T& item) const noexcept
    {
        // `if constexpr` discards non-matching branches at compile time without requiring virtual methods.
        if constexpr (is_component<T>::value)
        {
            if constexpr (detail::has_update_now<T>::value)
            {
                item.update(context.now);
            }
            else if constexpr (detail::has_update_delta<T>::value)
            {
                item.update(context.delta);
            }
            else if constexpr (detail::has_update_ticks<T>::value)
            {
                item.update(context.ticks);
            }
            else if constexpr (detail::has_update_void<T>::value)
            {
                item.update();
            }
        }
    }
};

/**
 * @brief Power-management lifecycle command dispatched across `service_graph` by `power_visitor`.
 */
enum class power_event : uint8_t
{
    suspend, /**< Quiesce active operations and release power-hungry hardware resources. */
    resume,  /**< Restore operations after a prior `suspend` event. */
    shutdown /**< Permanently stop threads, flush state, and release all resources. */
};

/**
 * @brief Converts a `power_event` enumerator into a static ASCII string for logging.
 *
 * @param event Power event value to format.
 * @return Null-terminated string literal (`"suspend"`, `"resume"`, or `"shutdown"`).
 */
inline const char* to_string(power_event event) noexcept
{
    switch (event)
    {
        case power_event::suspend:
        {
            return "suspend";
        }
        case power_event::resume:
        {
            return "resume";
        }
        case power_event::shutdown:
        {
            break;
        }
    }
    return "shutdown";
}

/**
 * @brief Compile-time composite visitor delivering `suspend`, `resume`, or `shutdown` to components.
 *
 * Enforces via `static_assert` that every `component_tag`-derived node implements all three power
 * methods. Non-component graph nodes (`config::*`, `data::store`) return `castle::status::ok`.
 */
struct power_visitor
{
    power_event event; /**< Power transition to invoke on each visited component. */

    /**
     * @brief Delivers `event` to `item` if `T` is a component; no-op returning `ok` otherwise.
     *
     * @tparam T Concrete node type in `service_graph`.
     * @param item Reference to the visited graph node.
     * @return Result of `item.suspend()`, `item.resume()`, or `item.shutdown()`, or `ok` for plain nodes.
     */
    template <typename T>
    castle::status operator()(T& item) const noexcept
    {
        if constexpr (is_component<T>::value)
        {
            static_assert(detail::has_power_api<T>::value,
                          "every gnss component must implement suspend(), resume() and shutdown()");
            switch (event)
            {
                case power_event::suspend:
                {
                    return item.suspend();
                }
                case power_event::resume:
                {
                    return item.resume();
                }
                case power_event::shutdown:
                {
                    break;
                }
            }
            return item.shutdown();
        }
        else
        {
            static_cast<void>(item);
            return castle::status::ok;
        }
    }
};

} // namespace core
} // namespace gnss

#endif // GNSS_CORE_VISITORS_HPP
