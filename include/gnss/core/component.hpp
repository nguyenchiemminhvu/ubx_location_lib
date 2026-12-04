/**
 * @file component.hpp
 * @brief Static (CRTP, no virtual) component contract shared by every node of the service graph.
 *
 * A component is any graph object deriving from `component<Derived>`. It must provide
 * `castle::status suspend()`, `castle::status resume()` and `castle::status shutdown()`; the
 * power visitor enforces this at compile time. It may provide one tick hook among
 * `update(time_point)`, `update(milliseconds)`, `update(tick_count)` and `update()`.
 * Plain graph objects (configuration structs, the data store) are not components and are skipped
 * by every traversal.
 */
#ifndef GNSS_CORE_COMPONENT_HPP
#define GNSS_CORE_COMPONENT_HPP

#include "gnss/common/types.hpp"

#include "castle/core/traits.hpp"
#include "castle/sync/atomic.hpp"

#include <stdint.h>

namespace gnss
{
namespace core
{

/**
 * @brief Empty marker base class identifying `service_graph` nodes that participate in component traversals.
 *
 * Static visitors (`core::power_visitor`, `core::update_visitor`) test `is_component<T>` via
 * `is_base_of<component_tag, T>` at compile time and skip plain configuration/store nodes.
 */
struct component_tag
{
};

/**
 * @brief Runtime power/lifecycle states of a service component.
 *
 * Components start in `created`, enter `active` directly during `init()` / `start()` (no initial
 * `resume()` call required), toggle between `active` and `suspended`, and terminate in `stopped`.
 */
enum class power_state : uint8_t
{
    created = 0U,   /**< Constructed in the object graph; `init()` has not completed yet. */
    active = 1U,    /**< Running normally and eligible for periodic tick updates. */
    suspended = 2U, /**< Low-power quiesced state; hardware released or timers paused. */
    stopped = 3U    /**< Permanently shut down; worker threads joined and resources released. */
};
/**
 * @brief Thread-safe power-state machine: created -> active <-> suspended -> stopped.
 *
 * Each transition helper returns true only for the caller that performed the transition, so a
 * component runs its suspend/resume/shutdown work exactly once even under concurrent requests.
 */
class lifecycle
{
public:
    /**
     * @brief Atomically transitions from `power_state::created` to `power_state::active`.
     *
     * @return `true` if this call performed the `created -> active` transition; `false` otherwise.
     */
    bool activate() noexcept
    {
        return transition(power_state::created, power_state::active);
    }

    /**
     * @brief Atomically transitions from `power_state::active` to `power_state::suspended`.
     *
     * @return `true` if this call performed the `active -> suspended` transition; `false` otherwise.
     */
    bool suspend() noexcept
    {
        return transition(power_state::active, power_state::suspended);
    }

    /**
     * @brief Atomically transitions from `power_state::suspended` back to `power_state::active`.
     *
     * Only takes effect when currently `suspended`; calling while already `active`, `created`, or
     * `stopped` is a safe no-op returning `false`.
     *
     * @return `true` if this call performed the `suspended -> active` transition; `false` otherwise.
     */
    bool resume() noexcept
    {
        return transition(power_state::suspended, power_state::active);
    }

    /**
     * @brief Unconditionally transitions to `power_state::stopped` from any non-stopped state.
     *
     * @return `true` for the first caller that transitions into `stopped`; `false` if already stopped.
     */
    bool stop() noexcept
    {
        const uint8_t previous = state_.exchange(static_cast<uint8_t>(power_state::stopped),
                                                 castle::memory_order_acq_rel);
        return previous != static_cast<uint8_t>(power_state::stopped);
    }

    /**
     * @brief Reads the current `power_state` with acquire memory ordering.
     *
     * @return Current lifecycle power state.
     */
    power_state state() const noexcept
    {
        return static_cast<power_state>(state_.load(castle::memory_order_acquire));
    }

    /**
     * @brief Convenience check testing whether the current state is `power_state::active`.
     *
     * @return `true` when `state() == power_state::active`; `false` otherwise.
     */
    bool is_active() const noexcept
    {
        return state() == power_state::active;
    }

private:
    /**
     * @brief Performs a strong atomic compare-and-swap state transition (`from -> to`).
     *
     * Uses `memory_order_acq_rel` on success so state setup performed prior to transition is visible
     * to threads observing the new state.
     *
     * @param from Required current state for the transition to succeed.
     * @param to Target state written when the current state equals `from`.
     * @return `true` if the state changed from `from` to `to`; `false` otherwise.
     */
    bool transition(power_state from, power_state to) noexcept
    {
        uint8_t expected = static_cast<uint8_t>(from);
        return state_.compare_exchange_strong(expected, static_cast<uint8_t>(to),
                                              castle::memory_order_acq_rel,
                                              castle::memory_order_acquire);
    }

    castle::atomic<uint8_t> state_{static_cast<uint8_t>(power_state::created)}; /**< Atomic encoded `power_state`. */
};

/**
 * @brief Non-copyable CRTP base class for all active components in `service_graph`.
 *
 * Embeds a thread-safe `lifecycle` state machine and tags `Derived` via `component_tag` without
 * introducing a vtable pointer.
 *
 * @tparam Derived Concrete component class inheriting from `component<Derived>`.
 */
template <typename Derived>
class component : public component_tag
{
public:
    component(const component&) = delete;
    component& operator=(const component&) = delete;

    /**
     * @brief Queries this component's current power state (thread-safe).
     *
     * @return Current `power_state` of `lifecycle_`.
     */
    power_state power() const noexcept
    {
        return lifecycle_.state();
    }

protected:
    /** @brief Default-constructs the component in `power_state::created`. */
    component() noexcept = default;

    /** @brief Protected non-virtual destructor (components are owned statically by `service_graph`, never via base pointer). */
    ~component() = default;

    lifecycle lifecycle_{}; /**< Atomic power-state tracker managed by `Derived` transitions. */
};

/**
 * @brief Strongly typed wrapper around the monotonic tick counter passed to `update(tick_count)` hooks.
 *
 * Prevents accidental overload ambiguity against integer or duration types.
 */
struct tick_count
{
    uint32_t value = 0U; /**< Cumulative number of system-tick expirations since `tick_source` started. */
};

/**
 * @brief Compile-time type trait evaluating to `true_type` when `T` derives from `component_tag`.
 *
 * @tparam T Graph node type inspected by static visitors.
 */
template <typename T>
struct is_component : castle::meta::is_base_of<component_tag, T>
{
};

} // namespace core
} // namespace gnss

#endif // GNSS_CORE_COMPONENT_HPP
