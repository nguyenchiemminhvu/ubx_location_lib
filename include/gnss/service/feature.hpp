/**
 * @file feature.hpp
 * @brief CRTP base of service-layer features: own event-handler thread + data-store subscription.
 *
 * Notification path (never blocks the publisher):
 *
 *   store.publish<Port>(T) --> port_dispatchers_[Port] (only subscribed ports/types are attached)
 *                          --> port_pending_[Port] inbox (coalesces per port; wakes on 0 -> pending)
 *                          --> post drain() to this feature's castle::events::event_handler
 *   store.publish(GlobalT) --> global_dispatcher_ --> global_pending_ inbox --> post drain()
 *   feature thread:        drain() -> Derived::on_updates(changes) -> read snapshots from store
 *
 * Each feature subscribes selectively per port (`subscribe_port`), across all receiver ports
 * (`subscribe_all_ports`), and/or to global status types (`subscribe_global` / `subscribe`), and
 * only attaches observers to the pools it actually uses. Power events run Derived hooks on the
 * feature thread and wait for completion.
 *
 * Derived requirements: optionally shadow `on_updates(const update_set&)`, `on_suspend()`,
 * `on_resume()`, `on_shutdown()`; declare `friend class feature<Derived, ...>`.
 */
#ifndef GNSS_SERVICE_FEATURE_HPP
#define GNSS_SERVICE_FEATURE_HPP

#include "gnss/common/log.hpp"
#include "gnss/config/build_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/data/store.hpp"

#include "castle/core/status.hpp"
#include "castle/dsa/array.hpp"
#include "castle/events/event_handler.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/sync/sync.hpp"
#include "castle/utility/forward.hpp"

#include <stdint.h>

namespace gnss
{
namespace service
{

/**
 * @brief CRTP base class pairing a dedicated `sized_event_handler` worker thread with coalesced
 *        per-port and global `data::store` subscriptions.
 *
 * Guarantees that `store.publish()` never blocks on slow consumer work: observer dispatchers only
 * set bits in lock-free `update_inbox` instances and post a single `drain()` callback on `0 -> non-zero`
 * bitmask transitions.
 *
 * @tparam Derived Concrete service feature class deriving from `feature<Derived, EventCapacity, StackSize>`.
 * @tparam EventCapacity Maximum queued events in the feature's `event_handler` ring (`16U` default).
 * @tparam StackSize Worker thread stack size in bytes (`GNSS_CFG_DEFAULT_STACK_SIZE` default).
 */
template <typename Derived,
          castle::size_type EventCapacity = 16U,
          castle::size_type StackSize = static_cast<castle::size_type>(GNSS_CFG_DEFAULT_STACK_SIZE)>
class feature : public core::component<Derived>,
                protected castle::events::sized_event_handler<EventCapacity, StackSize>
{
public:
    /**
     * @brief Transitions the feature to `suspended` and executes `Derived::on_suspend()` synchronously
     *        on the feature's worker thread.
     *
     * While suspended, incoming `data::store` notifications continue coalescing in `port_pending_` /
     * `global_pending_` without invoking `Derived::on_updates()` until `resume()`.
     *
     * @return `ok` on success or if already suspended, or `time_out` / queue error if the hook failed.
     */
    castle::status suspend() noexcept
    {
        if (!this->lifecycle_.suspend())
        {
            return castle::status::ok;
        }
        return attached_ ? run_hook(hook::suspend) : castle::status::ok;
    }

    /**
     * @brief Transitions the feature from `suspended` back to `active`, runs `Derived::on_resume()`,
     *        and posts `drain()` to consume updates accumulated while suspended.
     *
     * @return `ok` on success (or no-op if not `suspended`), or `time_out` / queue error if the hook failed.
     */
    castle::status resume() noexcept
    {
        if (!this->lifecycle_.resume())
        {
            return castle::status::ok;
        }
        if (!attached_)
        {
            return castle::status::ok;
        }
        const castle::status result = run_hook(hook::resume);
        static_cast<void>(post([this]() noexcept { drain(); }));
        return result;
    }

    /**
     * @brief Detaches all registered `data::store` observers, runs `Derived::on_shutdown()` on the
     *        feature thread, and joins the worker thread.
     *
     * @return `ok` on clean shutdown, or the first hook/join error encountered.
     */
    castle::status shutdown() noexcept
    {
        if (!this->lifecycle_.stop())
        {
            return castle::status::ok;
        }
        if (!attached_)
        {
            return handler_type::shutdown();
        }
        detach_observers();
        const castle::status flushed = run_hook(hook::shutdown);
        const castle::status joined = handler_type::shutdown();
        return (flushed != castle::status::ok) ? flushed : joined;
    }

protected:
    /** @brief Underlying single-thread Castle event handler type. */
    using handler_type = castle::events::sized_event_handler<EventCapacity, StackSize>;
    /** @brief Multi-port + global update bitmask batch type passed to `Derived::on_updates()`. */
    using update_set = data::store::update_set_type;
    /** @brief Single-port stream update bitmask type. */
    using port_update_set = data::store::port_update_set_type;
    /** @brief Global pool update bitmask type. */
    using global_update_set = data::store::global_update_set_type;

    /**
     * @brief Constructs the feature base bound to `store` and wires coalescing inbox wake callbacks.
     *
     * @param store Central data store to subscribe to and read snapshots from.
     * @param name Static thread/logger name (up to 15 chars on POSIX `pthread_setname_np`).
     */
    feature(data::store& store, const char* name) noexcept
        : store_(store)
        , name_(name)
    {
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            port_pending_[idx].set_wake([this]() noexcept
            {
                static_cast<void>(post([this]() noexcept { drain(); }));
            });
        }
        global_pending_.set_wake([this]() noexcept
        {
            static_cast<void>(post([this]() noexcept { drain(); }));
        });
    }

    /** @brief Protected non-virtual destructor (owned statically inside `service_graph`). */
    ~feature() = default;

    /** @brief Binds per-port stream types on one specific UART port (call before attach()). */
    template <typename... Ts>
    void subscribe_port(port_index port_idx = control_port) noexcept
    {
        static_assert(sizeof...(Ts) > 0U, "subscribe_port requires at least one type");
        static_assert((data::is_port_value<Ts>::value && ...),
                      "subscribe_port only accepts per-port stream types");
        if (port_idx >= max_ports)
        {
            return;
        }
        port_subscribed_[port_idx] = true;
        // C++17 fold expression binds each requested stream type Ts to set its bit in port_pending_.
        (port_dispatchers_[port_idx].template bind<Ts>([this, port_idx]() noexcept
        {
            port_pending_[port_idx].notify(port_update_set::template of<Ts>());
        }), ...);
    }

    /** @brief Binds per-port stream types on compile-time `Port` (call before attach()). */
    template <port_index Port, typename... Ts>
    void subscribe_port() noexcept
    {
        static_assert(Port < max_ports, "port index out of range");
        subscribe_port<Ts...>(Port);
    }

    /** @brief Binds per-port stream types across every UART port `0 .. max_ports - 1`. */
    template <typename... Ts>
    void subscribe_all_ports() noexcept
    {
        static_assert(sizeof...(Ts) > 0U, "subscribe_all_ports requires at least one type");
        static_assert((data::is_port_value<Ts>::value && ...),
                      "subscribe_all_ports only accepts per-port stream types");
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            subscribe_port<Ts...>(idx);
        }
    }

    /** @brief Binds global status/metadata types (`hal_status`, `diagnostic_status`, ...). */
    template <typename... Ts>
    void subscribe_global() noexcept
    {
        static_assert(sizeof...(Ts) > 0U, "subscribe_global requires at least one type");
        static_assert((data::is_global_value<Ts>::value && ...),
                      "use subscribe_port or subscribe_all_ports for per-port stream types");
        global_subscribed_ = true;
        // C++17 fold expression binds each requested global type Ts to set its bit in global_pending_.
        (global_dispatcher_.template bind<Ts>([this]() noexcept
        {
            global_pending_.notify(global_update_set::template of<Ts>());
        }), ...);
    }

    /** @brief Alias for `subscribe_global<Ts...>()` on non-port-scoped store types. */
    template <typename... Ts>
    void subscribe() noexcept
    {
        subscribe_global<Ts...>();
    }

    /** @brief Registers bound dispatchers with the store and marks the feature active. */
    castle::status attach() noexcept
    {
        if (!handler_type::initialized())
        {
            log::error(name_, "event handler thread failed to start");
            return castle::status::system_call_error;
        }
        handler_type::set_thread_name(name_);
        static_cast<void>(this->lifecycle_.activate());
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            if (port_subscribed_[idx])
            {
                if (!store_.add_port_observer(idx, &port_dispatchers_[idx]))
                {
                    detach_observers();
                    log::error(name_, "data store port observer capacity exhausted");
                    return castle::status::full;
                }
                port_attached_[idx] = true;
            }
        }
        if (global_subscribed_)
        {
            if (!store_.add_global_observer(&global_dispatcher_))
            {
                detach_observers();
                log::error(name_, "data store global observer capacity exhausted");
                return castle::status::full;
            }
            global_attached_ = true;
        }
        attached_ = true;
        return castle::status::ok;
    }

    /** @brief Marks the feature disabled in lifecycle and stops its unused worker thread. */
    castle::status init_disabled() noexcept
    {
        log::info(name_, "disabled");
        static_cast<void>(this->lifecycle_.activate());
        return handler_type::shutdown();
    }

    /** @brief Posts work to this feature's own thread. */
    template <typename Callable>
    castle::status post(Callable&& callable) noexcept
    {
        return handler_type::post_event(CASTLE_FORWARD<Callable>(callable));
    }

    /**
     * @brief Returns whether this feature is currently in `core::power_state::active`.
     *
     * @return `true` when active; `false` when created, suspended, or stopped.
     */
    bool active() const noexcept
    {
        return this->lifecycle_.is_active();
    }

    // Default hooks; Derived hides them when it needs to flush or re-initialise.
    /** @brief Default no-op update hook for command-only features without store subscriptions. */
    void on_updates(const update_set& changes) noexcept
    {
        static_cast<void>(changes);
    }

    /** @brief Default no-op suspend hook; shadowed by `Derived::on_suspend()` when needed. */
    void on_suspend() noexcept
    {
    }

    /** @brief Default no-op resume hook; shadowed by `Derived::on_resume()` when needed. */
    void on_resume() noexcept
    {
    }

    /** @brief Default no-op shutdown hook; shadowed by `Derived::on_shutdown()` when needed. */
    void on_shutdown() noexcept
    {
    }

    /** @brief Central data store reference accessible to `Derived` subclasses. */
    data::store& store_;
    /** @brief Subsystem tag / OS thread name of this feature. */
    const char* name_;

private:
    /** @brief Power-lifecycle hook selector dispatched onto the feature worker thread by `run_hook()`. */
    enum class hook : uint8_t
    {
        /** @brief Invoke `Derived::on_suspend()`. */
        suspend,
        /** @brief Invoke `Derived::on_resume()`. */
        resume,
        /** @brief Invoke `Derived::on_shutdown()`. */
        shutdown
    };

    /** @brief Maximum wait duration for a synchronous power hook (`on_suspend`/`on_resume`/`on_shutdown`) to finish. */
    static constexpr gnss::milliseconds hook_timeout{1000};

    /** @brief Unregisters all attached per-port and global dispatchers from `store_`. */
    void detach_observers() noexcept
    {
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            if (port_attached_[idx])
            {
                static_cast<void>(store_.remove_port_observer(idx, &port_dispatchers_[idx]));
                port_attached_[idx] = false;
            }
        }
        if (global_attached_)
        {
            static_cast<void>(store_.remove_global_observer(&global_dispatcher_));
            global_attached_ = false;
        }
    }

    /** @brief Atomically drains and clears pending update bitmasks across all subscribed pools. */
    update_set take_pending() noexcept
    {
        update_set changes{};
        for (port_index idx = 0U; idx < max_ports; ++idx)
        {
            if (port_subscribed_[idx])
            {
                changes.ports[idx] = port_pending_[idx].take();
            }
        }
        if (global_subscribed_)
        {
            changes.global = global_pending_.take();
        }
        return changes;
    }

    /** @brief Feature-thread worker callback that takes pending updates and invokes `Derived::on_updates()`. */
    void drain() noexcept
    {
        if (!active())
        {
            // Leave the bits pending: no further wake-ups until resume() drains them.
            return;
        }
        const update_set changes = take_pending();
        if (!changes.empty())
        {
            derived().on_updates(changes);
        }
    }

    /**
     * @brief Posts a lifecycle hook to the feature thread and waits synchronously via monotonic ticket barrier.
     *
     * @param which Lifecycle hook to execute on the feature thread.
     * @return `ok` when completed within `hook_timeout`, `time_out` on deadline expiry, or queue post status.
     */
    castle::status run_hook(hook which) noexcept
    {
        // Monotonic ticket barrier pairs release store on worker thread with acquire poll on caller thread.
        const uint32_t ticket = hook_requested_.fetch_add(1U, castle::memory_order_acq_rel) + 1U;
        const castle::status posted = post([this, which, ticket]() noexcept
        {
            switch (which)
            {
                case hook::suspend:
                {
                    derived().on_suspend();
                    break;
                }
                case hook::resume:
                {
                    derived().on_resume();
                    break;
                }
                case hook::shutdown:
                {
                    derived().on_shutdown();
                    break;
                }
            }
            hook_completed_.store(ticket, castle::memory_order_release);
        });
        if (posted != castle::status::ok)
        {
            return posted;
        }
        const bool done = castle::sync::wait_until([this, ticket]() noexcept
        {
            return hook_completed_.load(castle::memory_order_acquire) >= ticket;
        }, hook_timeout);
        if (!done)
        {
            log::warning(name_, "power hook did not complete within ", hook_timeout.count(), " ms");
            return castle::status::time_out;
        }
        return castle::status::ok;
    }

    /** @brief Static CRTP downcast to `Derived&` (zero-overhead compile-time polymorphism). */
    Derived& derived() noexcept
    {
        return static_cast<Derived&>(*this);
    }

    /** @brief Per-port observer dispatchers bound to subscribed stream types. */
    castle::dsa::array<data::store::port_dispatcher_type, max_ports> port_dispatchers_{};
    /** @brief Per-port lock-free coalescing update bitmask inboxes. */
    castle::dsa::array<data::store::port_inbox_type, max_ports> port_pending_{};
    /** @brief Marks which UART ports have at least one `subscribe_port` binding. */
    castle::dsa::array<bool, max_ports> port_subscribed_{};
    /** @brief Tracks which per-port dispatchers are currently registered with `store_`. */
    castle::dsa::array<bool, max_ports> port_attached_{};
    /** @brief Observer dispatcher bound to subscribed global store types. */
    data::store::global_dispatcher_type global_dispatcher_{};
    /** @brief Lock-free coalescing update bitmask inbox for global store types. */
    data::store::global_inbox_type global_pending_{};
    /** @brief True when at least one `subscribe_global` binding was configured. */
    bool global_subscribed_ = false;
    /** @brief True while `global_dispatcher_` is registered with `store_`. */
    bool global_attached_ = false;
    /** @brief True after `attach()` succeeded (distinguishes enabled vs `init_disabled()` features). */
    bool attached_ = false;
    /** @brief Monotonic ticket counter incremented by callers requesting a synchronous power hook. */
    castle::atomic<uint32_t> hook_requested_{0U};
    /** @brief Monotonic ticket counter updated by the feature thread upon completing each power hook. */
    castle::atomic<uint32_t> hook_completed_{0U};
};

} // namespace service
} // namespace gnss

#endif // GNSS_SERVICE_FEATURE_HPP
