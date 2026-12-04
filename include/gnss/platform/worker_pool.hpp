/**
 * @file worker_pool.hpp
 * @brief Shared castle::events::thread_pool for slow or blocking jobs (recovery dispatch, file I/O).
 *
 * Features hand jobs here instead of blocking their own event thread. Capacity is fixed: when
 * every slot is busy submit() fails and the caller decides (drop, retry later).
 */
#ifndef GNSS_PLATFORM_WORKER_POOL_HPP
#define GNSS_PLATFORM_WORKER_POOL_HPP

#include "gnss/config/build_config.hpp"
#include "gnss/core/component.hpp"

#include "castle/core/status.hpp"
#include "castle/events/thread_pool.hpp"
#include "castle/sync/atomic.hpp"
#include "castle/utility/forward.hpp"

namespace gnss
{
namespace platform
{

/**
 * @brief Fixed-capacity background thread pool component for blocking I/O and cross-layer recovery jobs.
 *
 * Wraps `castle::events::sized_thread_pool` inside the `core::component` lifecycle contract so
 * job submission is gated atomically across `init()`, `suspend()`, `resume()`, and `shutdown()`.
 */
class worker_pool final : public core::component<worker_pool>
{
public:
    /** @brief Number of persistent background worker threads spawned by the pool. */
    static constexpr castle::size_type thread_count = 2U;
    /** @brief Maximum number of queued tasks awaiting execution before `submit()` returns `full`. */
    static constexpr castle::size_type task_capacity = 16U;
    /** @brief Per-worker stack size in bytes configured by `GNSS_CFG_WORKER_POOL_STACK_SIZE`. */
    static constexpr castle::size_type stack_size = static_cast<castle::size_type>(GNSS_CFG_WORKER_POOL_STACK_SIZE);

    /** @brief Constructs the underlying `sized_thread_pool` and starts its worker threads idle. */
    worker_pool() noexcept = default;

    /**
     * @brief Verifies worker threads started, names them `"gnss_work*"`, and opens job submission.
     *
     * @return `castle::status::ok` on success, or `castle::status::system_call_error` if threads failed.
     */
    castle::status init() noexcept;
    /**
     * @brief Closes the submission gate (`accepting_ = false`); already queued jobs finish running.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Re-opens job submission after a prior `suspend()`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Rejects new submissions and stops/joins all worker threads.
     *
     * @return `castle::status::ok` on clean join, or `castle::status::system_call_error` on failure.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Enqueues `job` for asynchronous execution on one of the pool's worker threads.
     *
     * Thread-safe and non-blocking. Callers must not pass callables exceeding `thread_pool`'s
     * inline callable storage size.
     *
     * @tparam Callable Move/copy-constructible zero-argument callable (`void()`).
     * @param job Task functor forwarded into the bounded task queue.
     * @return `ok` if queued, `invalid_state` while suspended/stopped/uninitialized, or `full` if
     *         all `task_capacity` queue slots are occupied.
     */
    template <typename Callable>
    castle::status submit(Callable&& job) noexcept
    {
        if (!accepting_.load(castle::memory_order_acquire))
        {
            return castle::status::invalid_state;
        }
        return pool_.submit(CASTLE_FORWARD<Callable>(job)) ? castle::status::ok : castle::status::full;
    }

private:
    /** @brief Underlying fixed-capacity Castle thread pool with deterministic stack sizing. */
    castle::events::sized_thread_pool<thread_count, task_capacity, stack_size> pool_{};
    /** @brief Atomic gate controlling whether `submit()` accepts new jobs. */
    castle::atomic<bool> accepting_{false};
};

} // namespace platform
} // namespace gnss

#endif // GNSS_PLATFORM_WORKER_POOL_HPP
