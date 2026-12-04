/**
 * @file signal_scope.hpp
 * @brief Keeps asynchronous process signals away from the service's own threads.
 *
 * POSIX delivers a process-directed signal (SIGINT, SIGTERM, ...) to any thread that does not
 * block it. If a worker thread receives SIGTERM, a host main() waiting in pause() never wakes up.
 * Threads inherit the signal mask of their creator, so the service blocks these signals while its
 * object graph (and therefore every Castle event_handler / thread_pool thread) is constructed and
 * restores the creator's mask afterwards. The tick thread re-enables only its own timer signal.
 */
#ifndef GNSS_COMMON_SIGNAL_SCOPE_HPP
#define GNSS_COMMON_SIGNAL_SCOPE_HPP

#include "castle/core/config.hpp"

#if CASTLE_USING_POSIX_APIS && !CASTLE_USING_ZEPHYR
    #include <pthread.h>
    #include <signal.h>
#endif

namespace gnss
{

#if CASTLE_USING_POSIX_APIS && !CASTLE_USING_ZEPHYR

/**
 * @brief Populates `set` with all asynchronous process/timer signals that worker threads must block.
 *
 * Includes termination/reload signals (`SIGINT`, `SIGTERM`, `SIGHUP`, `SIGQUIT`), user signals
 * (`SIGUSR1`, `SIGUSR2`), the POSIX interval-timer signal (`SIGALRM`), and broken-pipe (`SIGPIPE`).
 *
 * @param[out] set POSIX signal set initialized and populated in place.
 */
inline void fill_async_signal_set(sigset_t& set) noexcept
{
    static_cast<void>(::sigemptyset(&set));
    static_cast<void>(::sigaddset(&set, SIGINT));
    static_cast<void>(::sigaddset(&set, SIGTERM));
    static_cast<void>(::sigaddset(&set, SIGHUP));
    static_cast<void>(::sigaddset(&set, SIGQUIT));
    static_cast<void>(::sigaddset(&set, SIGUSR1));
    static_cast<void>(::sigaddset(&set, SIGUSR2));
    static_cast<void>(::sigaddset(&set, SIGALRM));
    static_cast<void>(::sigaddset(&set, SIGPIPE));
}

#endif // CASTLE_USING_POSIX_APIS && !CASTLE_USING_ZEPHYR

/**
 * @brief Blocks the asynchronous signal set in the calling thread until restore() or destruction.
 *
 * Declare it as the first member of an owner whose later members create threads; call restore()
 * from the owner's constructor body once those threads exist. No-op on RTOS targets without POSIX
 * process signals.
 */
class async_signal_block
{
public:
    /**
     * @brief Masks asynchronous signals in the calling thread and saves its prior signal mask.
     *
     * Subsequent threads spawned while this guard is active inherit the blocked mask via
     * `pthread_create()`. No-op when `CASTLE_USING_POSIX_APIS` is disabled.
     */
    async_signal_block() noexcept
    {
#if CASTLE_USING_POSIX_APIS && !CASTLE_USING_ZEPHYR
        sigset_t blocked;
        fill_async_signal_set(blocked);
        active_ = (::pthread_sigmask(SIG_BLOCK, &blocked, &saved_) == 0);
#endif
    }

    /**
     * @brief Restores the calling thread's saved signal mask if `restore()` has not yet been called.
     */
    ~async_signal_block()
    {
        restore();
    }

    async_signal_block(const async_signal_block&) = delete;
    async_signal_block& operator=(const async_signal_block&) = delete;

    /**
     * @brief Explicitly restores the calling thread's original signal mask.
     *
     * Idempotent: safe to call early in an owner's constructor body and again during destruction.
     */
    void restore() noexcept
    {
#if CASTLE_USING_POSIX_APIS && !CASTLE_USING_ZEPHYR
        if (active_)
        {
            static_cast<void>(::pthread_sigmask(SIG_SETMASK, &saved_, nullptr));
            active_ = false;
        }
#endif
    }

private:
#if CASTLE_USING_POSIX_APIS && !CASTLE_USING_ZEPHYR
    sigset_t saved_{};     /**< Calling thread's original signal mask captured before blocking. */
    bool active_ = false;  /**< True while `saved_` is valid and has not yet been restored. */
#endif
};

} // namespace gnss

#endif // GNSS_COMMON_SIGNAL_SCOPE_HPP
