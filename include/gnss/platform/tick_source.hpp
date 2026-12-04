/**
 * @file tick_source.hpp
 * @brief 10 ms system tick: POSIX timer -> signal_ipc_event -> tick thread -> tick_timer -> updates.
 *
 * - A POSIX timer (timer_create, CLOCK_MONOTONIC) is directed at the tick thread only
 *   (SIGEV_THREAD_ID + SIGALRM), so no other thread of the process is interrupted.
 * - The SIGALRM handler is a castle::events::signal_ipc_event callback that only adds the
 *   expirations (1 + timer overruns) to an atomic counter: async-signal-safe.
 * - The tick thread sleeps in sigsuspend(), drains the counter and feeds it to a
 *   castle::events::tick_timer, whose callback hands one core::tick_context per expiry to the
 *   owner (the location_service walks every component's update hook with it).
 * Updates therefore run in a normal thread context, serialized, never in signal context.
 */
#ifndef GNSS_PLATFORM_TICK_SOURCE_HPP
#define GNSS_PLATFORM_TICK_SOURCE_HPP

#include "gnss/config/build_config.hpp"
#include "gnss/core/component.hpp"
#include "gnss/core/visitors.hpp"

#include "castle/callbacks/function.hpp"
#include "castle/callbacks/subscription.hpp"
#include "castle/core/config.hpp"
#include "castle/core/status.hpp"
#include "castle/events/event_handler.hpp"
#include "castle/events/tick_timer.hpp"
#include "castle/sync/atomic.hpp"

#include <stdint.h>
#if CASTLE_USING_ZEPHYR
    #include <zephyr/kernel.h>
#elif CASTLE_USING_POSIX_APIS
    #include <pthread.h>
    #include <signal.h>
    #include <time.h>
#endif
namespace gnss
{
namespace platform
{

/**
 * @brief Deterministic 10 ms monotonic time-base component driving all `update(...)` hooks in `service_graph`.
 *
 * Isolates OS timer interrupts/signals onto a dedicated background thread (`gnss_tick`) so periodic
 * component updates always execute sequentially in normal thread context rather than ISR or POSIX
 * signal-handler context.
 */
class tick_source final
    : public core::component<tick_source>,
      private castle::events::sized_event_handler<2U, static_cast<castle::size_type>(GNSS_CFG_TICK_STACK_SIZE)>
{
    /** @brief Dedicated single-thread Castle event handler hosting the blocking `run()` timer loop. */
    using handler_type =
        castle::events::sized_event_handler<2U, static_cast<castle::size_type>(GNSS_CFG_TICK_STACK_SIZE)>;

public:
    /** @brief Non-allocating callback type invoked once per elapsed tick expiration. */
    using tick_callback = castle::callbacks::function<void(const core::tick_context&)>;

    /** @brief Nominal system tick interval (`GNSS_CFG_TICK_PERIOD_MS`, default `10 ms`). */
    static constexpr gnss::milliseconds period{static_cast<int64_t>(GNSS_CFG_TICK_PERIOD_MS)};
    static_assert(period.count() > 0, "tick_source::period must be positive");

    /** @brief Constructs the tick thread in `power_state::created` with timer disarmed. */
    tick_source() noexcept = default;

    /**
     * @brief Registers the per-tick callback invoked on the `gnss_tick` thread; must be called before `init()`.
     *
     * @param callback Callable receiving `const core::tick_context&` on each tick expiration.
     */
    void set_callback(tick_callback callback) noexcept;

    /**
     * @brief Configures the platform timer (`timer_create` or `k_timer`), starts `run()`, and waits until armed.
     *
     * @return `ok` when the timer loop is running, `invalid_callback` if `set_callback()` was omitted,
     *         `time_out` if the worker thread failed to reach readiness, or `system_call_error`.
     */
    castle::status init() noexcept;
    /**
     * @brief Disarms the OS timer and blocks until any in-flight `dispatch()` pass finishes.
     *
     * Guarantees downstream components in reverse-order `suspend()` are never raced by a concurrent tick.
     *
     * @return `ok` once quiescent, or `time_out` if an in-flight tick callback hung past `setup_timeout`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Marks the delta clock for rebasing and re-arms the periodic OS timer after `suspend()`.
     *
     * @return `ok` on success, or `system_call_error` if re-arming the kernel timer failed.
     */
    castle::status resume() noexcept;
    /**
     * @brief Disarms and deletes the OS timer, wakes `run()`, joins the tick thread, and uninstalls signal handlers.
     *
     * @return Result of joining the underlying `event_handler` thread.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Returns the cumulative number of ticks dispatched since `init()` (thread-safe).
     *
     * @return Relaxed atomic count of completed `dispatch()` invocations.
     */
    uint32_t ticks() const noexcept;

private:
    /** @brief Dedicated `gnss_tick` thread entry loop waiting on `sigsuspend()` (POSIX) or `k_sem` (Zephyr). */
    void run() noexcept;
    /** @brief Builds one `core::tick_context` with drift-free delta timing and invokes `callback_`. */
    void dispatch() noexcept;
#if CASTLE_USING_ZEPHYR
    /** @brief Zephyr `k_timer` ISR expiry callback: increments `pending_` and signals `wake_sem_`. */
    static void on_zephyr_timer(struct k_timer* timer) noexcept;
#else
    /** @brief Async-signal-safe `SIGALRM` callback: folds `1 + timer_getoverrun()` into `pending_`. */
    void on_signal() noexcept;
#endif
    /** @brief Arms (`enable == true`) or disarms (`enable == false`) the underlying OS interval timer. */
    bool arm(bool enable) noexcept;

    /** @brief Owner-supplied callback walking `service_graph` with `core::update_visitor`. */
    tick_callback callback_{};
    /** @brief Castle software tick wheel converting raw expiration counts into sequential `dispatch()` calls. */
    castle::events::tick_timer<1U> timer_{};
#if !CASTLE_USING_ZEPHYR
    /** @brief RAII subscription handle for the process-wide `SIGALRM` `signal_ipc_event` slot. */
    castle::callbacks::subscription subscription_{};
#endif

    // Tick-thread state.
#if CASTLE_USING_ZEPHYR
    /** @brief Zephyr kernel periodic timer object (`10 ms` period). */
    struct k_timer zephyr_timer_{};
    /** @brief Binary semaphore waking `run()` from `on_zephyr_timer` ISR and `shutdown()`. */
    struct k_sem wake_sem_{};
#else
    /** @brief POSIX `CLOCK_MONOTONIC` interval timer handle targeting `gnss_tick` via `SIGEV_THREAD_ID`. */
    timer_t timer_id_{};
    /** @brief POSIX thread ID of `gnss_tick`, used by `shutdown()` to wake `sigsuspend()` via `pthread_kill`. */
    pthread_t thread_{};
#endif
    /** @brief Monotonic millisecond stamp of the previous `dispatch()` call (used for telescoping deltas). */
    gnss::milliseconds last_ms_{0};
    /** @brief Cumulative tick counter owned by the `gnss_tick` thread. */
    core::tick_count count_{};

    // Cross-thread state.
    /** @brief True while `timer_id_` / `zephyr_timer_` is valid and created. */
    castle::atomic<bool> timer_created_{false};
    /** @brief Set by `run()` once timer creation and initial `arm(true)` have completed. */
    castle::atomic<bool> loop_ready_{false};
    /** @brief True while `run()` is executing on the `gnss_tick` thread. */
    castle::atomic<bool> loop_running_{false};
    /** @brief Signals `run()` to exit its main loop during `shutdown()`. */
    castle::atomic<bool> stop_{false};
    /** @brief True when tick expirations should be forwarded to `timer_.on_tick()`. */
    castle::atomic<bool> armed_{false};
    /** @brief Requests `dispatch()` to rebase `last_ms_` on the first tick after boot or `resume()`. */
    castle::atomic<bool> rebase_{true};
    /** @brief True while `timer_.on_tick()` is actively invoking component `update` hooks. */
    castle::atomic<bool> dispatching_{false};
    /** @brief Encoded `castle::status` from timer initialization inside `run()`. */
    castle::atomic<uint8_t> setup_status_{static_cast<uint8_t>(castle::status::ok)};
    /** @brief Lock-free accumulator of unprocessed timer expirations (including POSIX overruns). */
    castle::atomic<uint32_t> pending_{0U};
    /** @brief Relaxed atomic mirror of `count_.value` readable from any thread via `ticks()`. */
    castle::atomic<uint32_t> total_ticks_{0U};
};

} // namespace platform
} // namespace gnss

#endif // GNSS_PLATFORM_TICK_SOURCE_HPP
