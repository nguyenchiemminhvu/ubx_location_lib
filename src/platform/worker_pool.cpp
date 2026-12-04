/**
 * @file worker_pool.cpp
 * @brief Lifecycle implementation of the shared `platform::worker_pool` component.
 */
#include "gnss/platform/worker_pool.hpp"

#include "gnss/common/log.hpp"

namespace gnss
{
namespace platform
{

namespace
{

/** @brief Log subsystem tag for worker-pool lifecycle messages. */
constexpr const char* tag = "workers";

} // namespace

/**
 * @brief Verifies background threads are running, assigns OS thread names, and enables `submit()`.
 *
 * @return `castle::status::ok` on success, or `castle::status::system_call_error` if threads failed.
 */
castle::status worker_pool::init() noexcept
{
    if (!pool_.running())
    {
        log::error(tag, "thread pool failed to start");
        return castle::status::system_call_error;
    }
    pool_.set_thread_names("gnss_work");
    accepting_.store(true, castle::memory_order_release);
    static_cast<void>(lifecycle_.activate());
    log::info(tag, thread_count, " threads, ", task_capacity, " task slots");
    return castle::status::ok;
}

/**
 * @brief Atomically closes the submission gate when entering `suspended`.
 *
 * @return Always `castle::status::ok`.
 */
castle::status worker_pool::suspend() noexcept
{
    if (lifecycle_.suspend())
    {
        // Jobs already queued still run; new ones are refused until resume().
        accepting_.store(false, castle::memory_order_release);
    }
    return castle::status::ok;
}

/**
 * @brief Re-opens the submission gate when resuming from `suspended`.
 *
 * @return Always `castle::status::ok`.
 */
castle::status worker_pool::resume() noexcept
{
    if (lifecycle_.resume())
    {
        accepting_.store(true, castle::memory_order_release);
    }
    return castle::status::ok;
}

/**
 * @brief Closes job submission and stops/joins all underlying `sized_thread_pool` workers.
 *
 * @return `castle::status::ok` on clean join, or `castle::status::system_call_error`.
 */
castle::status worker_pool::shutdown() noexcept
{
    if (!lifecycle_.stop())
    {
        return castle::status::ok;
    }
    accepting_.store(false, castle::memory_order_release);
    return pool_.stop() ? castle::status::ok : castle::status::system_call_error;
}

} // namespace platform
} // namespace gnss
