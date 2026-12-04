/**
 * @file recorder.cpp
 * @brief Lock-free SPSC capture and background `.rec` file writer implementation of `hal::recorder`.
 */
#include "gnss/ubx_hal/recorder.hpp"

#include "gnss/common/log.hpp"

namespace gnss
{
namespace hal
{

namespace
{

/** @brief Log subsystem tag for raw stream recording messages. */
constexpr const char* tag = "recorder";
/** @brief Maximum synchronous wait time (`2000 ms`) to flush and close `.rec` files during `shutdown()`. */
constexpr gnss::milliseconds finish_timeout{2000};

} // namespace

/**
 * @details Binds `config_` while leaving SPSC capture channels inactive until `init()` or `start()`.
 */
recorder::recorder(const config::transport_config& config) noexcept
    : config_(config)
{
}

/**
 * @brief Starts the `gnss_rec` thread and optionally begins boot recording (or stops thread when disabled).
 *
 * @return `ok` on success, or thread/queue startup error.
 */
castle::status recorder::init() noexcept
{
    if (!config_.record_enabled)
    {
        log::info(tag, "disabled");
        static_cast<void>(lifecycle_.activate());
        return handler_type::shutdown();
    }
    if (!handler_type::initialized())
    {
        log::error(tag, "recorder thread failed to start");
        return castle::status::system_call_error;
    }
    handler_type::set_thread_name("gnss_rec");
    static_cast<void>(lifecycle_.activate());
    const bool boot_replay = config_.replay_enabled && config_.replay_on_boot && !config_.replay_prefix.empty();
    if (config_.record_on_boot && !boot_replay && !config_.record_prefix.empty())
    {
        return start(config_.record_prefix);
    }
    return castle::status::ok;
}

/**
 * @brief Tick-thread hook posting at most one coalesced `drain()` event every `drain_period` (`50 ms`).
 *
 * @param delta Elapsed monotonic duration since the previous tick [ms].
 */
void recorder::update(gnss::milliseconds delta) noexcept
{
    if (!config_.record_enabled || !recording_.load(castle::memory_order_acquire))
    {
        since_drain_ = gnss::milliseconds(0);
        return;
    }
    since_drain_ += delta;
    if (since_drain_ < drain_period)
    {
        return;
    }
    since_drain_ = gnss::milliseconds(0);
    if (!drain_posted_.exchange(true, castle::memory_order_acq_rel)
        && (handler_type::post_event([this]() noexcept { drain(); }) != castle::status::ok))
    {
        drain_posted_.store(false, castle::memory_order_release);
    }
}

/** @brief Queues an immediate `drain()` pass when entering `suspended` while recording is active. */
castle::status recorder::suspend() noexcept
{
    if (lifecycle_.suspend() && config_.record_enabled && recording_.load(castle::memory_order_acquire))
    {
        // Flush what is queued; recording continues after resume.
        static_cast<void>(handler_type::post_event([this]() noexcept { drain(); }));
    }
    return castle::status::ok;
}

/** @brief Transitions lifecycle from `suspended` back to `active`. */
castle::status recorder::resume() noexcept
{
    static_cast<void>(lifecycle_.resume());
    return castle::status::ok;
}

/** @brief Synchronously flushes/closes active `.rec` files before shutting down `gnss_rec`. */
castle::status recorder::shutdown() noexcept
{
    if (!lifecycle_.stop())
    {
        return castle::status::ok;
    }
    if (config_.record_enabled && recording_.load(castle::memory_order_acquire))
    {
        // event_handler::shutdown() discards queued events, so wait for the flush explicitly.
        static_cast<void>(stop_and_wait(finish_timeout));
    }
    return handler_type::shutdown();
}

/** @brief Starts recording enabled ports using the configured default `record_prefix`. */
castle::status recorder::start() noexcept
{
    return start(config_.record_prefix);
}

/**
 * @details Copies `prefix` into `pending_prefix_` under `pending_lock_` and posts `begin()` onto `gnss_rec`.
 */
castle::status recorder::start(const config::path_string& prefix) noexcept
{
    if (!config_.record_enabled)
    {
        return castle::status::unsupported;
    }
    if (prefix.empty())
    {
        return castle::status::invalid_argument;
    }
    {
        castle::sync::scoped_lock guard(pending_lock_);
        pending_prefix_ = prefix;
    }
    return handler_type::post_event([this]() noexcept
    {
        config::path_string target{};
        {
            castle::sync::scoped_lock guard(pending_lock_);
            target = pending_prefix_;
        }
        begin(target);
    });
}

/** @brief Posts asynchronous `finish()` onto the `gnss_rec` thread to flush and close `.rec` files. */
castle::status recorder::stop() noexcept
{
    if (!config_.record_enabled)
    {
        return castle::status::unsupported;
    }
    return handler_type::post_event([this]() noexcept { finish(); });
}

/**
 * @details Allocates a monotonic `stop_ticket_req_` ticket, posts `finish()`, and polls `stop_ticket_done_`.
 */
castle::status recorder::stop_and_wait(gnss::milliseconds timeout) noexcept
{
    if (!config_.record_enabled)
    {
        return castle::status::unsupported;
    }
    const uint32_t ticket = stop_ticket_req_.fetch_add(1U, castle::memory_order_acq_rel) + 1U;
    const castle::status posted = handler_type::post_event([this, ticket]() noexcept
    {
        finish();
        stop_ticket_done_.store(ticket, castle::memory_order_release);
    });
    if (posted != castle::status::ok)
    {
        return posted;
    }
    const bool done = castle::sync::wait_until([this, ticket]() noexcept
    {
        return stop_ticket_done_.load(castle::memory_order_acquire) >= ticket;
    }, timeout);
    return done ? castle::status::ok : castle::status::time_out;
}

/** @brief Returns `true` when at least one port channel is actively recording. */
bool recorder::recording() const noexcept
{
    return recording_.load(castle::memory_order_acquire);
}

/**
 * @details Acquires 1 KiB SPSC write slots without blocking, dropping chunks and bumping `dropped` if full.
 */
void recorder::capture(port_index port, const uint8_t* data, castle::size_type size) noexcept
{
    if (!config_.record_enabled)
    {
        return;
    }
    channel& target = channels_[port];
    if (!target.active.load(castle::memory_order_acquire))
    {
        return;
    }
    while (size != 0U)
    {
        const castle::size_type chunk = (size < record_format::max_chunk) ? size : record_format::max_chunk;
        ring_type::buffer_handle slot{};
        if (target.ring.acquire_write(slot) != castle::status::ok)
        {
            // Storage cannot keep up: drop rather than stall the receive loop.
            target.dropped.fetch_add(1U, castle::memory_order_relaxed);
            return;
        }
        uint8_t* out = slot.write_view().data();
        for (castle::size_type i = 0U; i < chunk; ++i)
        {
            out[i] = data[i];
        }
        static_cast<void>(slot.commit(chunk));
        target.bytes.fetch_add(chunk, castle::memory_order_relaxed);
        data += chunk;
        size -= chunk;
    }
}

/**
 * @brief Closes any prior session, clears stale ring slots, and opens `<prefix>.port<N>.rec` for enabled ports.
 *
 * @param prefix Base file prefix for the new recording session.
 */
void recorder::begin(const config::path_string& prefix) noexcept
{
    finish();
    discard_pending();
    bool any = false;
    for (port_index port = 0U; port < max_ports; ++port)
    {
        channel& target = channels_[port];
        if (!config_.ports[port].enabled || config_.ports[port].device.empty())
        {
            continue;
        }
        record_format::path_type path{};
        int error = 0;
        if ((record_format::make_path(prefix, port, path) != castle::status::ok)
            || (target.file.open(castle::io::file::file_config(path.c_str(), false, true, true, true), &error)
                != castle::status::ok))
        {
            log::error(tag, "cannot create ", path, " (errno ", error, ")");
            continue;
        }
        target.bytes.store(0U, castle::memory_order_relaxed);
        target.dropped.store(0U, castle::memory_order_relaxed);
        target.active.store(true, castle::memory_order_release);
        any = true;
        log::info(tag, "recording port ", port, " to ", path);
    }
    recording_.store(any, castle::memory_order_release);
}

/**
 * @brief Stops producers (`channel::active = false`), drains queued chunks, `fsync`s, and closes `.rec` files.
 */
void recorder::finish() noexcept
{
    if (!recording_.load(castle::memory_order_acquire))
    {
        return;
    }
    for (channel& target : channels_)
    {
        target.active.store(false, castle::memory_order_release);
    }
    drain();
    for (port_index port = 0U; port < max_ports; ++port)
    {
        channel& target = channels_[port];
        if (!target.file.is_open())
        {
            continue;
        }
        static_cast<void>(target.file.sync());
        static_cast<void>(target.file.close());
        log::info(tag, "port ", port, " recording closed: ", target.bytes.load(castle::memory_order_relaxed),
                  " bytes, ", target.dropped.load(castle::memory_order_relaxed), " buffers dropped");
    }
    recording_.store(false, castle::memory_order_release);
}

/**
 * @brief Consumes all committed SPSC slots across ports on `gnss_rec` and writes them to open `.rec` files.
 */
void recorder::drain() noexcept
{
    drain_posted_.store(false, castle::memory_order_release);
    for (port_index port = 0U; port < max_ports; ++port)
    {
        channel& target = channels_[port];
        ring_type::buffer_handle slot{};
        while (target.ring.acquire_read(slot) == castle::status::ok)
        {
            const ring_type::const_buffer_view view = slot.read_view();
            if (target.file.is_open())
            {
                castle::size_type written = 0U;
                if (target.file.write_all(view.data(), view.size(), written) != castle::status::ok)
                {
                    target.dropped.fetch_add(1U, castle::memory_order_relaxed);
                }
            }
            static_cast<void>(slot.release());
        }
    }
}

/**
 * @brief Discards any unread slots remaining in per-port SPSC rings without writing to disk.
 */
void recorder::discard_pending() noexcept
{
    for (channel& target : channels_)
    {
        ring_type::buffer_handle slot{};
        while (target.ring.acquire_read(slot) == castle::status::ok)
        {
            static_cast<void>(slot.release());
        }
    }
}

} // namespace hal
} // namespace gnss
