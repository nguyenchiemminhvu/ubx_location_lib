/**
 * @file ubx_controller.cpp
 * @brief Implementation of `hal::ubx_controller` chunked `CFG-VALGET`/`CFG-VALSET` sync and UBX commands.
 */
#include "gnss/ubx_hal/ubx_controller.hpp"

#include "gnss/common/log.hpp"

#include "castle/dsa/array_view.hpp"
#include "castle/sync/sync.hpp"
#include "castle_ext/codecs/hex.hpp"
#include "castle_ext/protocols/ubx/config_keys.hpp"
#include "castle_ext/protocols/ubx/messages/cfg_rst.hpp"
#include "castle_ext/protocols/ubx/messages/esf_meas.hpp"
#include "castle_ext/protocols/ubx/payload_writer.hpp"

namespace gnss
{
namespace hal
{

namespace
{

/** @brief Log subsystem tag for receiver control-plane operations. */
constexpr const char* tag = "ubx-ctrl";

namespace ubx = castle::protocols::ubx;

/** @brief Maximum number of configuration keys packed per `CFG-VALGET` / `CFG-VALSET` transaction (`64`). */
constexpr castle::size_type chunk_size = ubx::messages::CFG_MAX_KEYS;

/** @brief Valid bitmask (`RAM | BBR | FLASH`) for `UBX-CFG-VALSET` `layers` byte. */
constexpr uint8_t valid_valset_layers_mask =
    ubx::messages::cfg_valset<>::LAYERS_RAM
    | ubx::messages::cfg_valset<>::LAYERS_BBR
    | ubx::messages::cfg_valset<>::LAYERS_FLASH;

/**
 * @brief Checks whether entry `index` is the final occurrence of its `key_id` within `entries`.
 */
bool is_last_occurrence(castle::dsa::array_view<const ubx_controller::config_entry> entries,
                        castle::size_type index) noexcept
{
    const uint32_t key_id = entries[index].key_id;
    for (castle::size_type later = index + 1U; later < entries.size(); ++later)
    {
        if (entries[later].key_id == key_id)
        {
            return false;
        }
    }
    return true;
}
/** @brief CFG-UART1-BAUDRATE: the control port is wired to receiver UART1. */
constexpr uint32_t control_uart_baud_key = 0x40520001U;

/** @brief `CFG-NAVSPG-USRDAT` (`L` boolean): enables user-defined reference ellipsoid datum. */
constexpr uint32_t cfg_navspg_usrdat_key = 0x10110061U;
/** @brief `CFG-NAVSPG-USRDAT_MAJA` (`R8` double): user-defined ellipsoid semi-major axis [m]. */
constexpr uint32_t cfg_navspg_usrdat_maja_key = 0x50110062U;
/** @brief `CFG-NAVSPG-USRDAT_FLAT` (`R8` double): user-defined ellipsoid inverse flattening `1/f`. */
constexpr uint32_t cfg_navspg_usrdat_flat_key = 0x50110063U;

/** @brief UBX-ESF-MEAS sensor type 5: z-axis gyroscope angular rate [`deg/s * 2^12`]. */
constexpr uint8_t esf_sensor_z_gyro = 5U;
/** @brief UBX-ESF-MEAS sensor type 6: front-left wheel ticks (bits `[0..22]` count, bit `23` backward). */
constexpr uint8_t esf_sensor_fl_wheel_ticks = 6U;
/** @brief UBX-ESF-MEAS sensor type 7: front-right wheel ticks (bits `[0..22]` count, bit `23` backward). */
constexpr uint8_t esf_sensor_fr_wheel_ticks = 7U;
/** @brief UBX-ESF-MEAS sensor type 8: rear-left wheel ticks (bits `[0..22]` count, bit `23` backward). */
constexpr uint8_t esf_sensor_rl_wheel_ticks = 8U;
/** @brief UBX-ESF-MEAS sensor type 9: rear-right wheel ticks (bits `[0..22]` count, bit `23` backward). */
constexpr uint8_t esf_sensor_rr_wheel_ticks = 9U;
/** @brief UBX-ESF-MEAS sensor type 10: single-tick vehicle speed [`m/s * 10^-3`, i.e. `mm/s`]. */
constexpr uint8_t esf_sensor_speed = 10U;
/** @brief UBX-ESF-MEAS sensor type 11: gyroscope temperature [`degC * 10^-2`]. */
constexpr uint8_t esf_sensor_gyro_temp = 11U;
/** @brief UBX-ESF-MEAS sensor type 12: x-axis gyroscope angular rate [`deg/s * 2^12`]. */
constexpr uint8_t esf_sensor_x_gyro = 12U;
/** @brief UBX-ESF-MEAS sensor type 13: y-axis gyroscope angular rate [`deg/s * 2^12`]. */
constexpr uint8_t esf_sensor_y_gyro = 13U;
/** @brief UBX-ESF-MEAS sensor type 14: x-axis accelerometer specific force [`m/s^2 * 2^10`]. */
constexpr uint8_t esf_sensor_x_accel = 14U;
/** @brief UBX-ESF-MEAS sensor type 16: y-axis accelerometer specific force [`m/s^2 * 2^10`]. */
constexpr uint8_t esf_sensor_y_accel = 16U;
/** @brief UBX-ESF-MEAS sensor type 17: z-axis accelerometer specific force [`m/s^2 * 2^10`]. */
constexpr uint8_t esf_sensor_z_accel = 17U;

/**
 * @brief Encodes a physical `dr_sensor_measurement` into the signed 24-bit UBX-ESF-MEAS `dataField` format.
 *
 * Returns `sensor.raw_value` verbatim when non-zero; otherwise scales `sensor.value` according to
 * u-blox fixed-point conventions for wheel ticks, gyroscopes (`2^-12 deg/s`), accelerometers
 * (`2^-10 m/s^2`), speed (`mm/s`), and temperature (`0.01 degC`).
 *
 * @param sensor Input sensor type, optional raw 24-bit word, and physical value.
 * @param backward True when vehicle motion / wheel-tick direction is reverse.
 * @return Sign-extended 24-bit integer ready for `esf_meas_datum::data_value`.
 */
int32_t encode_esf_sensor_value(const data::dr_sensor_measurement& sensor, bool backward) noexcept
{
    if (sensor.raw_value != 0)
    {
        return sensor.raw_value;
    }
    switch (sensor.type)
    {
        case esf_sensor_fl_wheel_ticks:
        case esf_sensor_fr_wheel_ticks:
        case esf_sensor_rl_wheel_ticks:
        case esf_sensor_rr_wheel_ticks:
        {
            // Wheel ticks pack unsigned 23-bit tick count in bits [0..22] and direction polarity in bit 23.
            const uint32_t ticks = static_cast<uint32_t>(sensor.value) & 0x007FFFFFU;
            const uint32_t dir = backward ? 0x00800000U : 0U;
            return ubx::messages::detail::esf_data_field(ticks | dir);
        }
        case esf_sensor_gyro_temp:
        {
            return static_cast<int32_t>(sensor.value * 1e2);
        }
        case esf_sensor_z_gyro:
        case esf_sensor_x_gyro:
        case esf_sensor_y_gyro:
        {
            // Gyroscope rates use signed Q12 fixed-point scaling (1 LSB = 2^-12 deg/s).
            return static_cast<int32_t>(sensor.value * 4096.0);
        }
        case esf_sensor_x_accel:
        case esf_sensor_y_accel:
        case esf_sensor_z_accel:
        {
            // Accelerations use signed Q10 fixed-point scaling (1 LSB = 2^-10 m/s^2).
            return static_cast<int32_t>(sensor.value * 1024.0);
        }
        case esf_sensor_speed:
        {
            const int32_t scaled = static_cast<int32_t>(sensor.value * 1000.0);
            return (backward && (scaled > 0)) ? -scaled : scaled;
        }
        default:
        {
            break;
        }
    }
    return static_cast<int32_t>(sensor.value);
}

/**
 * @brief Linearly searches a decoded `CFG-VALGET` response for `key_id`.
 *
 * @param response Decoded `UBX-CFG-VALGET` message (`<= 64` entries).
 * @param key_id 32-bit configuration key ID to locate.
 * @return Pointer to the matching entry, or `nullptr` if absent.
 */
const ubx::messages::cfg_valget_entry* find_entry(const ubx_controller::valget_response& response,
                                                  uint32_t key_id) noexcept
{
    for (const ubx::messages::cfg_valget_entry& item : response.entries)
    {
        if (item.key_id == key_id)
        {
            return &item;
        }
    }
    return nullptr;
}

/** @brief Key name for logs (`uart1_baudrate`), or "unnamed" for an ID outside castle's key table. */
const char* key_name(uint32_t key_id) noexcept
{
    const char* name = ubx::config::find_key_name(key_id);
    return (name != nullptr) ? name : "unnamed";
}

} // namespace

/**
 * @details Binds `config_` and `transport_` references; `sequence_` is populated later in `init()`.
 */
ubx_controller::ubx_controller(const config::controller_config& config, gnss_transport& transport) noexcept
    : config_(config)
    , transport_(transport)
{
}

/**
 * @brief Builds the chunk synchronization `action_sequence` and activates `gnss_ctrl` (or shuts down if disabled).
 *
 * @return `ok` on success, or sequence/thread initialization error.
 */
castle::status ubx_controller::init() noexcept
{
    if (!config_.enabled)
    {
        log::info(tag, "chip control disabled");
        static_cast<void>(lifecycle_.activate());
        return handler_type::shutdown();
    }
    if (!handler_type::initialized())
    {
        log::error(tag, "event handler thread failed to start");
        return castle::status::system_call_error;
    }
    handler_type::set_thread_name("gnss_ctrl");
    // Built here (not in the constructor) so host overrides of the timings are honoured.
    castle::status result = sequence_.add_delay(config_.settle_delay);
    if (!config_.force_write)
    {
        result = (result == castle::status::ok) ? sequence_.add_call([this]() noexcept { step_request_values(); })
                                                : result;
        result = (result == castle::status::ok) ? sequence_.add_delay(config_.response_timeout) : result;
    }
    result = (result == castle::status::ok) ? sequence_.add_call([this]() noexcept { step_apply_differences(); }) : result;
    result = (result == castle::status::ok) ? sequence_.add_delay(config_.ack_timeout) : result;
    result = (result == castle::status::ok) ? sequence_.add_call([this]() noexcept { step_verify(); }) : result;
    if (result != castle::status::ok)
    {
        log::error(tag, "cannot build the synchronization sequence: ", log::to_string(result));
        return result;
    }
    if (!config_.sync_enabled || config_.config_file.empty())
    {
        log::info(tag, "receiver configuration synchronization disabled");
    }
    else
    {
        log::info(tag, "desired configuration file ", config_.config_file, ", VALSET layers ",
                  log::hex(config_.valset_layers), ", retry ", config_.retry_delay.count(), " ms",
                  config_.force_write ? ", forced write (no CFG-VALGET)" : "");
    }
    static_cast<void>(lifecycle_.activate());
    return castle::status::ok;
}

/**
 * @brief Tick-thread hook accumulating elapsed milliseconds and posting one coalesced `advance()` event.
 *
 * @param delta Elapsed monotonic duration since the previous tick [ms].
 */
void ubx_controller::update(gnss::milliseconds delta) noexcept
{
    if (!config_.enabled || !running_.load(castle::memory_order_acquire))
    {
        return;
    }
    pending_elapsed_ms_.fetch_add(delta.count(), castle::memory_order_acq_rel);
    if (advance_posted_.exchange(true, castle::memory_order_acq_rel))
    {
        return;   // an advance is already queued; it will consume the accumulated time
    }
    if (handler_type::post_event([this]() noexcept { advance(); }) != castle::status::ok)
    {
        advance_posted_.store(false, castle::memory_order_release);
    }
}

/** @brief Posts `abort_sync()` to stop active synchronization when entering `suspended`. */
castle::status ubx_controller::suspend() noexcept
{
    if (!lifecycle_.suspend())
    {
        return castle::status::ok;
    }
    if (config_.enabled)
    {
        static_cast<void>(handler_type::post_event([this]() noexcept
        {
            abort_sync();
            abort_all_valsets(castle::status::interrupted);
        }));
    }
    return castle::status::ok;
}

/** @brief Transitions lifecycle back to `active` (`gnss_hal` triggers config re-sync). */
castle::status ubx_controller::resume() noexcept
{
    // The HAL restarts the synchronization once the ports are back.
    static_cast<void>(lifecycle_.resume());
    return castle::status::ok;
}

/** @brief Halts sequence advancement and joins the `gnss_ctrl` worker thread. */
castle::status ubx_controller::shutdown() noexcept
{
    if (!lifecycle_.stop())
    {
        return castle::status::ok;
    }
    running_.store(false, castle::memory_order_release);
    // Joins the controller thread; pending (including delayed retry) events are discarded.
    const castle::status stopped = handler_type::shutdown();
    abort_all_valsets(castle::status::interrupted);
    return stopped;
}

/** @brief Returns `true` when chip control is enabled in `config_`. */
bool ubx_controller::enabled() const noexcept
{
    return config_.enabled;
}

/** @brief Bumps `sync_epoch_` and posts `begin_sync()` onto `gnss_ctrl`. */
castle::status ubx_controller::start_config_sync() noexcept
{
    if (!config_.enabled)
    {
        return castle::status::ok;
    }
    return handler_type::post_event([this]() noexcept
    {
        ++sync_epoch_;
        begin_sync();
    });
}

/**
 * @details Issues a monotonic cancellation ticket to `gnss_ctrl` and waits up to `timeout` for `abort_sync()`.
 */
castle::status ubx_controller::cancel_config_sync(gnss::milliseconds timeout) noexcept
{
    if (!config_.enabled)
    {
        return castle::status::ok;
    }
    const uint32_t ticket = cancel_req_.fetch_add(1U, castle::memory_order_acq_rel) + 1U;
    const castle::status posted = handler_type::post_event([this, ticket]() noexcept
    {
        abort_sync();
        abort_all_valsets(castle::status::interrupted);
        cancel_done_.store(ticket, castle::memory_order_release);
    });
    if (posted != castle::status::ok)
    {
        return posted;
    }
    const bool done = castle::sync::wait_until([this, ticket]() noexcept
    {
        return cancel_done_.load(castle::memory_order_acquire) >= ticket;
    }, timeout);
    return done ? castle::status::ok : castle::status::time_out;
}

/** @brief Posts `send_restart(kind)` onto `gnss_ctrl`. */
castle::status ubx_controller::restart_receiver(restart_kind kind) noexcept
{
    if (!config_.enabled)
    {
        return castle::status::unsupported;
    }
    return handler_type::post_event([this, kind]() noexcept { send_restart(kind); });
}

/** @brief Posts `send_datum_poll()` onto `gnss_ctrl`. */
castle::status ubx_controller::query_datum() noexcept
{
    if (!config_.enabled)
    {
        return castle::status::unsupported;
    }
    return handler_type::post_event([this]() noexcept { send_datum_poll(); });
}

/**
 * @details Validates active lifecycle and encodes/sends `UBX-ESF-MEAS` directly on the caller thread.
 */
castle::status ubx_controller::send_dead_reckoning_input(const data::dead_reckoning_input& input) noexcept
{
    if (!config_.enabled)
    {
        return castle::status::unsupported;
    }
    if (!lifecycle_.is_active())
    {
        return castle::status::invalid_state;
    }
    send_esf_meas(input);
    return castle::status::ok;
}

castle::status ubx_controller::send_valset(castle::dsa::array_view<const config_entry> entries,
                                           uint8_t layers,
                                           valset_callback on_complete) noexcept
{
    if (!config_.enabled || !transport_.enabled(control_port) || transport_.replaying())
    {
        return castle::status::unsupported;
    }
    if (!lifecycle_.is_active())
    {
        return castle::status::invalid_state;
    }
    if (entries.empty()
        || ((layers & valid_valset_layers_mask) == 0U)
        || ((layers & static_cast<uint8_t>(~valid_valset_layers_mask)) != 0U))
    {
        return castle::status::invalid_argument;
    }

    constexpr castle::size_type max_total_entries = valset_queue_capacity * chunk_size;
    if (entries.size() > max_total_entries)
    {
        return castle::status::out_of_range;
    }

    castle::size_type unique_count = 0U;
    for (castle::size_type i = 0U; i < entries.size(); ++i)
    {
        if (ubx::value_byte_size(entries[i].key_id) == 0U)
        {
            return castle::status::invalid_argument;
        }
        if (is_last_occurrence(entries, i))
        {
            ++unique_count;
        }
    }

    const castle::size_type needed_chunks = (unique_count + chunk_size - 1U) / chunk_size;
    {
        castle::sync::scoped_lock guard(valset_lock_);
        if (!lifecycle_.is_active())
        {
            return castle::status::invalid_state;
        }
        if (needed_chunks > (valset_queue_capacity - valset_count_))
        {
            return castle::status::full;
        }

        const uint32_t batch_id = ++next_valset_batch_;
        castle::size_type cursor = 0U;
        for (castle::size_type chunk_idx = 0U; chunk_idx < needed_chunks; ++chunk_idx)
        {
            valset_slot& slot = valset_slots_[valset_tail_];
            slot.entries.clear();
            slot.layers = layers;
            slot.batch_id = batch_id;
            slot.on_complete = nullptr;
            if (needed_chunks == 1U)
            {
                slot.use_transaction = false;
                slot.tx_action = ubx::messages::cfg_transaction_action::transactionless;
            }
            else
            {
                slot.use_transaction = true;
                if (chunk_idx == 0U)
                {
                    slot.tx_action = ubx::messages::cfg_transaction_action::start;
                }
                else if ((chunk_idx + 1U) < needed_chunks)
                {
                    slot.tx_action = ubx::messages::cfg_transaction_action::ongoing;
                }
                else
                {
                    slot.tx_action = ubx::messages::cfg_transaction_action::apply;
                }
            }

            while ((cursor < entries.size()) && !slot.entries.full())
            {
                const castle::size_type idx = cursor++;
                if (!is_last_occurrence(entries, idx))
                {
                    continue;
                }
                config_entry masked{};
                static_cast<void>(ubx_config_file::make_entry(entries[idx].key_id, entries[idx].value, masked));
                static_cast<void>(slot.entries.push_back(masked));
            }

            if ((chunk_idx + 1U) == needed_chunks)
            {
                slot.on_complete = CASTLE_MOVE(on_complete);
            }
            valset_tail_ = (valset_tail_ + 1U) % valset_queue_capacity;
            ++valset_count_;
        }
    }

    if (!valset_pump_posted_.exchange(true, castle::memory_order_acq_rel))
    {
        const castle::status posted = handler_type::post_event([this]() noexcept { pump_valset(); });
        if (posted != castle::status::ok)
        {
            valset_pump_posted_.store(false, castle::memory_order_release);
            return posted;
        }
    }
    return castle::status::ok;
}

castle::status ubx_controller::send_valset(castle::dsa::array_view<const config_entry> entries,
                                           valset_callback on_complete) noexcept
{
    return send_valset(entries, config_.valset_layers, CASTLE_MOVE(on_complete));
}

castle::status ubx_controller::send_valset(const valset_message& message,
                                           valset_callback on_complete) noexcept
{
    return send_valset(
        castle::dsa::array_view<const config_entry>(message.entries.data(), message.entries.size()),
        message.layers,
        CASTLE_MOVE(on_complete));
}

castle::status ubx_controller::send_valset(uint32_t key_id,
                                           config_value value,
                                           uint8_t layers,
                                           valset_callback on_complete) noexcept
{
    const config_entry single{key_id, value};
    return send_valset(castle::dsa::array_view<const config_entry>(&single, 1U), layers, CASTLE_MOVE(on_complete));
}

castle::status ubx_controller::send_valset(uint32_t key_id,
                                           config_value value,
                                           valset_callback on_complete) noexcept
{
    return send_valset(key_id, value, config_.valset_layers, CASTLE_MOVE(on_complete));
}

castle::status ubx_controller::send_valset_sync(castle::dsa::array_view<const config_entry> entries,
                                                uint8_t layers,
                                                gnss::milliseconds timeout) noexcept
{
    struct sync_wait_state
    {
        castle::atomic<uint8_t> outcome{0U};
        castle::atomic<bool> completed{false};
    };
    sync_wait_state wait_state{};
    sync_wait_state* state_ptr = &wait_state;

    const castle::status queued = send_valset(entries, layers, [state_ptr](castle::status status) noexcept
    {
        state_ptr->outcome.store(static_cast<uint8_t>(status), castle::memory_order_relaxed);
        state_ptr->completed.store(true, castle::memory_order_release);
    });
    if (queued != castle::status::ok)
    {
        return queued;
    }

    const bool finished = castle::sync::wait_until([this, state_ptr]() noexcept
    {
        return state_ptr->completed.load(castle::memory_order_acquire) || !lifecycle_.is_active();
    }, timeout);
    if (wait_state.completed.load(castle::memory_order_acquire))
    {
        return static_cast<castle::status>(wait_state.outcome.load(castle::memory_order_relaxed));
    }
    return finished ? castle::status::interrupted : castle::status::time_out;
}

castle::status ubx_controller::send_valset_sync(castle::dsa::array_view<const config_entry> entries,
                                                gnss::milliseconds timeout) noexcept
{
    return send_valset_sync(entries, config_.valset_layers, timeout);
}

/** @brief Posts a received `UBX-ACK-ACK` / `UBX-ACK-NAK` from `ubx_stream<0>` onto `gnss_ctrl`. */
void ubx_controller::on_acknowledge(uint8_t acked_class, uint8_t acked_id, bool accepted) noexcept
{
    if (!config_.enabled)
    {
        return;
    }
    static_cast<void>(handler_type::post_event([this, acked_class, acked_id, accepted]() noexcept
    {
        handle_acknowledge(acked_class, acked_id, accepted);
    }));
}

/** @brief Publishes a received `UBX-CFG-VALGET` response into lock-free `valget_mailbox_`. */
void ubx_controller::on_valget(const valget_response& response) noexcept
{
    if (!config_.enabled)
    {
        return;
    }
    // Single writer: the control-port receiver thread.
    static_cast<void>(valget_mailbox_.publish(response));
}

/** @brief Reads the current `data::sync_state` with acquire ordering. */
data::sync_state ubx_controller::sync_state() const noexcept
{
    return static_cast<data::sync_state>(state_.load(castle::memory_order_acquire));
}

/** @brief Returns total synchronization attempts started since boot. */
uint32_t ubx_controller::sync_attempts() const noexcept
{
    return attempts_.load(castle::memory_order_relaxed);
}

/** @brief Returns total unique keys loaded from `config_.config_file`. */
uint16_t ubx_controller::config_items() const noexcept
{
    return items_.load(castle::memory_order_relaxed);
}

/** @brief Returns total keys written via `CFG-VALSET` in the last completed synchronization. */
uint16_t ubx_controller::config_items_changed() const noexcept
{
    return items_changed_.load(castle::memory_order_relaxed);
}

uint32_t ubx_controller::valset_sent_count() const noexcept
{
    return valset_sent_count_.load(castle::memory_order_relaxed);
}

uint32_t ubx_controller::valset_ack_count() const noexcept
{
    return valset_ack_count_.load(castle::memory_order_relaxed);
}

uint32_t ubx_controller::valset_error_count() const noexcept
{
    return valset_error_count_.load(castle::memory_order_relaxed);
}

/**
 * @brief Loads `config_file`, splits keys into 64-key chunks, polls `MON-VER`, and starts chunk `0`.
 */
void ubx_controller::begin_sync() noexcept
{
    if (!lifecycle_.is_active())
    {
        return;
    }
    if (!config_.enabled || !config_.sync_enabled || config_.config_file.empty() || !transport_.enabled(control_port))
    {
        set_state(data::sync_state::idle);
        return;
    }
    if (transport_.replaying())
    {
        // A recording cannot be configured; the replayed stream already reflects a configuration.
        log::info(tag, "replay input: receiver configuration synchronization skipped");
        set_state(data::sync_state::idle);
        return;
    }
    if (sequence_.is_running())
    {
        log::debug(tag, "synchronization already in progress");
        return;
    }
    if (active_valset_.active)
    {
        sync_deferred_ = true;
        log::debug(tag, "deferring configuration sync until active CFG-VALSET completes");
        return;
    }
    const uint32_t attempt = attempts_.fetch_add(1U, castle::memory_order_relaxed) + 1U;
    set_state(data::sync_state::loading);
    if (ubx_config_file::load(config_.config_file.c_str(), desired_) != castle::status::ok)
    {
        log::error(tag, "attempt ", attempt, ": cannot load ", config_.config_file);
        set_state(data::sync_state::failed);
        schedule_retry();
        return;
    }
    items_.store(static_cast<uint16_t>(desired_.size()), castle::memory_order_relaxed);
    if (desired_.empty())
    {
        log::info(tag, "nothing to synchronize");
        set_state(data::sync_state::synced);
        return;
    }
    // Ceiling integer division splits `desired_` into transactions of at most `CFG_MAX_KEYS` (64).
    chunk_count_ = (desired_.size() + chunk_size - 1U) / chunk_size;
    chunk_index_ = 0U;
    total_changed_ = 0U;
    log::info(tag, "attempt ", attempt, ": synchronizing ", desired_.size(), " keys in ", chunk_count_,
              " transaction(s)");
    if (config_.poll_version)
    {
        send_version_poll();
    }
    start_chunk();
}

/** @brief Resets per-chunk flags and starts `sequence_` for `chunk_index_`. */
void ubx_controller::start_chunk() noexcept
{
    failed_ = false;
    valset_sent_ = false;
    chunk_changed_ = 0U;
    pending_ = pending_request{};
    pending_elapsed_ms_.store(0, castle::memory_order_release);
    if (sequence_.start() != castle::status::ok)
    {
        fail("sequence start");
        set_state(data::sync_state::failed);
        schedule_retry();
        return;
    }
    set_state(data::sync_state::reading);
    update_running_flag();
}

/** @brief Consumes `pending_elapsed_ms_` on `gnss_ctrl` and advances `sequence_`. */
void ubx_controller::advance() noexcept
{
    advance_posted_.store(false, castle::memory_order_release);
    const int64_t elapsed = pending_elapsed_ms_.exchange(0, castle::memory_order_acq_rel);
    if (sequence_.is_running())
    {
        if (sequence_.update(gnss::milliseconds(elapsed)) == castle::patterns::action_sequence_state::completed)
        {
            finish_chunk();
        }
        return;
    }
    if (active_valset_.active)
    {
        active_valset_.elapsed += gnss::milliseconds(elapsed);
        if (active_valset_.elapsed >= config_.ack_timeout)
        {
            log::error(tag, "runtime CFG-VALSET timed out waiting for ACK");
            complete_active_valset(castle::status::time_out);
        }
    }
}

/** @brief Completes the current chunk, advancing to the next chunk, marking `synced`, or retrying on failure. */
void ubx_controller::finish_chunk() noexcept
{
    update_running_flag();
    if (failed_)
    {
        set_state(data::sync_state::failed);
        schedule_retry();
        pump_valset();
        return;
    }
    total_changed_ = static_cast<uint16_t>(total_changed_ + chunk_changed_);
    ++chunk_index_;
    if (chunk_index_ < chunk_count_)
    {
        start_chunk();
        return;
    }
    items_changed_.store(total_changed_, castle::memory_order_relaxed);
    set_state(data::sync_state::synced);
    log::info(tag, "configuration synchronized: ", total_changed_, " of ", desired_.size(), " keys updated");
    pump_valset();
}

/** @brief Invalidates delayed retries via `++sync_epoch_`, resets `sequence_`, and sets state to `idle`. */
void ubx_controller::abort_sync() noexcept
{
    ++sync_epoch_;
    sync_deferred_ = false;
    if (sequence_.is_running())
    {
        static_cast<void>(sequence_.reset());
        log::info(tag, "synchronization aborted");
    }
    set_state(data::sync_state::idle);
    update_running_flag();
}

/** @brief Posts a delayed `begin_sync()` retry guarded by `sync_epoch_` so cancelled epochs no-op. */
void ubx_controller::schedule_retry() noexcept
{
    if (!lifecycle_.is_active() || transport_.replaying())
    {
        return;
    }
    const uint32_t epoch = sync_epoch_;
    log::warning(tag, "retrying synchronization in ", config_.retry_delay.count(), " ms");
    const castle::status posted = handler_type::post_delayed_event(
        static_cast<uint64_t>(config_.retry_delay.count()), [this, epoch]() noexcept
        {
            // Ignore stale retry timers superseded by a newer `start_config_sync()` or `abort_sync()`.
            if (epoch == sync_epoch_)
            {
                begin_sync();
            }
        });
    if (posted != castle::status::ok)
    {
        log::error(tag, "cannot schedule retry: ", log::to_string(posted));
    }
}

/** @brief Sequence step: snapshots `valget_mailbox_` generation and sends `UBX-CFG-VALGET` for the chunk. */
void ubx_controller::step_request_values() noexcept
{
    if (failed_)
    {
        return;
    }
    if (!transport_.is_open(control_port))
    {
        fail("control port is not open");
        return;
    }
    ubx::messages::cfg_valget_poll<> poll{};
    poll.layer = ubx::config::UBX_CFG_VALGET_LAYER_RAM;
    for (castle::size_type i = chunk_begin(); i < chunk_end(); ++i)
    {
        static_cast<void>(poll.keys.push_back(desired_[i].key_id));
    }
    valget_generation_ = valget_mailbox_.get_snapshot().generation();
    pending_ = pending_request{ubx::UBX_CLASS_CFG, ubx::UBX_ID_CFG_VALGET, ack_result::none};
    const castle::status sent = send(poll);
    if (sent != castle::status::ok)
    {
        log::error(tag, "CFG-VALGET write failed: ", log::to_string(sent));
        fail("CFG-VALGET write");
        return;
    }
    log::info(tag, "CFG-VALGET ", poll.keys.size(), " keys (transaction ", chunk_index_ + 1U, "/", chunk_count_, ")");
}

/** @brief Sequence step: collects differing (or forced) keys and transmits `UBX-CFG-VALSET` if non-empty. */
void ubx_controller::step_apply_differences() noexcept
{
    if (failed_)
    {
        return;
    }
    ubx::messages::cfg_valset<> update{};
    update.layers = config_.valset_layers;
    if (config_.force_write)
    {
        if (!transport_.is_open(control_port))
        {
            fail("control port is not open");
            return;
        }
        set_state(data::sync_state::writing);
        for (castle::size_type i = chunk_begin(); i < chunk_end(); ++i)
        {
            static_cast<void>(update.entries.push_back(desired_[i]));
        }
    }
    else if (!collect_differences(update))
    {
        return;
    }
    chunk_changed_ = static_cast<uint16_t>(update.entries.size());
    if (update.entries.empty())
    {
        return;
    }
    pending_ = pending_request{ubx::UBX_CLASS_CFG, ubx::UBX_ID_CFG_VALSET, ack_result::none};
    const castle::status sent = send(update);
    if (sent != castle::status::ok)
    {
        log::error(tag, "CFG-VALSET write failed: ", log::to_string(sent));
        fail("CFG-VALSET write");
        return;
    }
    valset_sent_ = true;
    log::info(tag, "CFG-VALSET ", update.entries.size(), " of ", chunk_end() - chunk_begin(), " keys");
}

/**
 * @brief Compares `valget_mailbox_` against `desired_` for the current chunk and populates `update`.
 *
 * @param[out] update Outbound `UBX-CFG-VALSET` message populated with mismatched or missing keys.
 * @return `true` if a valid `CFG-VALGET` response arrived and was diffed; `false` after calling `fail()`.
 */
bool ubx_controller::collect_differences(ubx::messages::cfg_valset<>& update) noexcept
{
    if (pending_.result == ack_result::rejected)
    {
        fail("CFG-VALGET rejected by the receiver (unknown key in request?)");
        return false;
    }
    const castle_ext::data::snapshot<valget_response> response = valget_mailbox_.get_snapshot();
    // Generation unchanged means no fresh `CFG-VALGET` response was published since `step_request_values()`.
    if (response.generation() == valget_generation_)
    {
        fail("no CFG-VALGET response (receiver silent on UBX: baud rate, TX line or UART input protocol)");
        return false;
    }

    set_state(data::sync_state::writing);
    const uint32_t host_baud = transport_.active_baud(control_port);
    bool baud_kept = false;
    for (castle::size_type i = chunk_begin(); i < chunk_end(); ++i)
    {
        const ubx_config_file::entry& desired = desired_[i];
        const ubx::messages::cfg_valget_entry* current = find_entry(*response, desired.key_id);
        if (current == nullptr)
        {
            log::warning(tag, "key ", log::hex(desired.key_id, 4U), " ", key_name(desired.key_id),
                         " missing from the response, writing it");
            static_cast<void>(update.entries.push_back(desired));
            continue;
        }
        const uint64_t current_raw = ubx_config_file::mask_to_width(desired.key_id, current->value);
        if (current_raw == desired.value.raw)
        {
            continue;
        }
        // Guard against off-nominal host UART clocks: if the receiver is already answering at `host_baud`
        // while reporting a different internal `CFG-UART1-BAUDRATE`, rewriting that key to `host_baud`
        // would shift the receiver away from the actual working physical bit rate.
        if ((desired.key_id == control_uart_baud_key) && (current_raw != host_baud) && (desired.value.raw == host_baud))
        {
            log::warning(tag, "keeping ", key_name(desired.key_id), " at ", current_raw, " (desired ",
                         desired.value.raw, "): the receiver answers at this rate while the host port is set to ",
                         host_baud, " baud, so the host UART clock is off-nominal and a change would break the link");
            baud_kept = true;
            continue;
        }
        log::info(tag, "key ", log::hex(desired.key_id, 4U), " ", key_name(desired.key_id), " current ",
                  current_raw, " desired ", desired.value.raw);
        static_cast<void>(update.entries.push_back(desired));
    }
    if (update.entries.empty())
    {
        log::info(tag, "all ", chunk_end() - chunk_begin(), " keys already match",
                  baud_kept ? " (UART baud rate kept)" : "");
    }
    return true;
}

/** @brief Sequence step: verifies `UBX-CFG-VALSET` received `UBX-ACK-ACK` within `ack_timeout`. */
void ubx_controller::step_verify() noexcept
{
    if (failed_ || !valset_sent_)
    {
        return;
    }
    if (pending_.result == ack_result::accepted)
    {
        log::info(tag, "CFG-VALSET acknowledged");
        return;
    }
    fail((pending_.result == ack_result::rejected) ? "CFG-VALSET rejected by the receiver"
                                                   : "CFG-VALSET not acknowledged");
}

/** @brief Marks `failed_ = true` and logs the step failure `reason`. */
void ubx_controller::fail(const char* reason) noexcept
{
    failed_ = true;
    log::error(tag, "synchronization step failed: ", reason);
}

/** @brief Latches `accepted`/`rejected` when an incoming ACK/NAK matches `pending_`. */
void ubx_controller::handle_acknowledge(uint8_t acked_class, uint8_t acked_id, bool accepted) noexcept
{
    if ((pending_.msg_class == acked_class) && (pending_.msg_id == acked_id) && (pending_.result == ack_result::none))
    {
        pending_.result = accepted ? ack_result::accepted : ack_result::rejected;
    }
    log::debug(tag, accepted ? "ACK " : "NAK ", log::hex(acked_class), "/", log::hex(acked_id));
    if (active_valset_.active
        && (acked_class == ubx::UBX_CLASS_CFG)
        && (acked_id == ubx::UBX_ID_CFG_VALSET))
    {
        complete_active_valset(accepted ? castle::status::ok : castle::status::invalid_config);
    }
}

/** @brief Aborts any active config sync and sends `UBX-CFG-RST` (`hot`, `warm`, or `cold`). */
void ubx_controller::send_restart(restart_kind kind) noexcept
{
    ubx::messages::cfg_rst message{};
    const char* name = "cold";
    switch (kind)
    {
        case restart_kind::hot:
        {
            message = ubx::messages::cfg_rst::hot_start();
            name = "hot";
            break;
        }
        case restart_kind::warm:
        {
            message = ubx::messages::cfg_rst::warm_start();
            name = "warm";
            break;
        }
        case restart_kind::cold:
        {
            message = ubx::messages::cfg_rst::cold_start();
            break;
        }
    }
    // A reset drops the RAM configuration; any running synchronization is obsolete.
    abort_sync();
    abort_all_valsets(castle::status::interrupted);
    const castle::status sent = send(message);
    if (sent == castle::status::ok)
    {
        log::info(tag, "CFG-RST ", name, " start sent");
    }
    else
    {
        log::error(tag, "CFG-RST ", name, " start write failed: ", log::to_string(sent));
    }
}

/** @brief Encodes and sends an empty-payload `UBX-MON-VER` poll request on `control_port`. */
void ubx_controller::send_version_poll() noexcept
{
    castle::size_type written = 0U;
    const castle::status encoded = ubx::encode_frame(ubx::UBX_CLASS_MON, ubx::UBX_ID_MON_VER,
                                                     castle::dsa::array_view<const uint8_t>(),
                                                     frame_.data(), frame_.size(), written);
    if (encoded == castle::status::ok)
    {
        static_cast<void>(send_frame(written));
    }
}

/** @brief Encodes and sends a `UBX-CFG-VALGET` poll for the three `CFG-NAVSPG-USRDAT*` datum keys. */
void ubx_controller::send_datum_poll() noexcept
{
    if (!lifecycle_.is_active() || transport_.replaying() || !transport_.is_open(control_port))
    {
        return;
    }
    ubx::messages::cfg_valget_poll<> poll{};
    poll.layer = ubx::config::UBX_CFG_VALGET_LAYER_RAM;
    static_cast<void>(poll.keys.push_back(cfg_navspg_usrdat_key));
    static_cast<void>(poll.keys.push_back(cfg_navspg_usrdat_maja_key));
    static_cast<void>(poll.keys.push_back(cfg_navspg_usrdat_flat_key));
    static_cast<void>(send(poll));
}

/** @brief Encodes `input` into a stack-allocated `UBX-ESF-MEAS` frame and writes it to `control_port`. */
void ubx_controller::send_esf_meas(const data::dead_reckoning_input& input) noexcept
{
    if (transport_.replaying() || !transport_.is_open(control_port))
    {
        return;
    }
    ubx::messages::esf_meas<> message{};
    message.time_tag = input.time_tag.count();
    message.flags = input.flags;
    if (input.calibrated_time_tag_valid)
    {
        message.flags = static_cast<uint16_t>(message.flags | ubx::messages::esf_meas<>::FLAGS_CALIB_TTAG_VALID);
        message.calib_ttag = input.calibrated_time_tag.count();
    }
    message.id = input.provider_id;
    for (const data::dr_sensor_measurement& sensor : input.sensors)
    {
        ubx::messages::esf_meas_datum datum{};
        datum.data_type = sensor.type;
        datum.data_value = encode_esf_sensor_value(sensor, input.wheeltick_dir_backward);
        if (message.data.push_back(datum) != castle::status::ok)
        {
            break;
        }
    }
    castle::size_type written = 0U;
    castle::dsa::array<uint8_t, 256U> esf_frame{};
    if (ubx::encode_message(message, esf_frame.data(), esf_frame.size(), written) == castle::status::ok)
    {
        static_cast<void>(transport_.write(control_port, esf_frame.data(), written));
    }
}

void ubx_controller::pump_valset() noexcept
{
    valset_pump_posted_.store(false, castle::memory_order_release);

    while (!sequence_.is_running() && !active_valset_.active)
    {
        if (!lifecycle_.is_active() || transport_.replaying())
        {
            abort_all_valsets(castle::status::invalid_state);
            update_running_flag();
            return;
        }

        bool popped = false;
        {
            castle::sync::scoped_lock guard(valset_lock_);
            if (valset_count_ > 0U)
            {
                active_valset_.current = CASTLE_MOVE(valset_slots_[valset_head_]);
                valset_slots_[valset_head_] = valset_slot{};
                valset_head_ = (valset_head_ + 1U) % valset_queue_capacity;
                --valset_count_;
                popped = true;
            }
        }

        if (!popped)
        {
            update_running_flag();
            if (sync_deferred_)
            {
                sync_deferred_ = false;
                begin_sync();
            }
            return;
        }

        if (!transport_.is_open(control_port))
        {
            log::error(tag, "cannot send runtime CFG-VALSET: control port is closed");
            valset_error_count_.fetch_add(1U, castle::memory_order_relaxed);
            fail_valset_batch(active_valset_.current.batch_id,
                              active_valset_.current.on_complete,
                              castle::status::unavailable);
            active_valset_.current = valset_slot{};
            continue;
        }

        castle::status sent = castle::status::ok;
        if (active_valset_.current.use_transaction)
        {
            ubx::messages::cfg_valset_transaction<> message{};
            message.layers = active_valset_.current.layers;
            message.set_action(active_valset_.current.tx_action);
            message.entries = active_valset_.current.entries;
            sent = send(message);
        }
        else
        {
            ubx::messages::cfg_valset<> message{};
            message.layers = active_valset_.current.layers;
            message.entries = active_valset_.current.entries;
            sent = send(message);
        }

        if (sent != castle::status::ok)
        {
            log::error(tag, "runtime CFG-VALSET write failed: ", log::to_string(sent));
            valset_error_count_.fetch_add(1U, castle::memory_order_relaxed);
            fail_valset_batch(active_valset_.current.batch_id,
                              active_valset_.current.on_complete,
                              sent);
            active_valset_.current = valset_slot{};
            continue;
        }

        valset_sent_count_.fetch_add(1U, castle::memory_order_relaxed);
        pending_ = pending_request{ubx::UBX_CLASS_CFG, ubx::UBX_ID_CFG_VALSET, ack_result::none};
        active_valset_.elapsed = gnss::milliseconds(0);
        active_valset_.active = true;
        pending_elapsed_ms_.store(0, castle::memory_order_release);
        update_running_flag();
        log::info(tag, "runtime CFG-VALSET sent (", active_valset_.current.entries.size(),
                  " keys, layers ", log::hex(active_valset_.current.layers), ")");
        return;
    }
}

void ubx_controller::complete_active_valset(castle::status outcome) noexcept
{
    if (!active_valset_.active)
    {
        return;
    }
    valset_slot finished = CASTLE_MOVE(active_valset_.current);
    active_valset_.current = valset_slot{};
    active_valset_.active = false;
    active_valset_.elapsed = gnss::milliseconds(0);
    pending_ = pending_request{};
    update_running_flag();

    if (outcome == castle::status::ok)
    {
        valset_ack_count_.fetch_add(1U, castle::memory_order_relaxed);
        log::info(tag, "runtime CFG-VALSET acknowledged");
        if (finished.on_complete)
        {
            finished.on_complete(castle::status::ok);
        }
    }
    else
    {
        valset_error_count_.fetch_add(1U, castle::memory_order_relaxed);
        log::error(tag, "runtime CFG-VALSET rejected/failed: ", log::to_string(outcome));
        fail_valset_batch(finished.batch_id, finished.on_complete, outcome);
    }

    pump_valset();
}

void ubx_controller::fail_valset_batch(uint32_t batch_id,
                                       valset_callback& callback,
                                       castle::status outcome) noexcept
{
    valset_callback terminal = CASTLE_MOVE(callback);
    {
        castle::sync::scoped_lock guard(valset_lock_);
        while ((valset_count_ > 0U) && (valset_slots_[valset_head_].batch_id == batch_id))
        {
            if (valset_slots_[valset_head_].on_complete)
            {
                terminal = CASTLE_MOVE(valset_slots_[valset_head_].on_complete);
            }
            valset_slots_[valset_head_] = valset_slot{};
            valset_head_ = (valset_head_ + 1U) % valset_queue_capacity;
            --valset_count_;
        }
    }
    if (terminal)
    {
        terminal(outcome);
    }
}

void ubx_controller::abort_all_valsets(castle::status reason) noexcept
{
    if (active_valset_.active)
    {
        valset_callback active_cb = CASTLE_MOVE(active_valset_.current.on_complete);
        const uint32_t active_batch = active_valset_.current.batch_id;
        active_valset_.current = valset_slot{};
        active_valset_.active = false;
        active_valset_.elapsed = gnss::milliseconds(0);
        pending_ = pending_request{};
        update_running_flag();
        fail_valset_batch(active_batch, active_cb, reason);
    }

    while (true)
    {
        valset_callback cb{nullptr};
        bool found = false;
        {
            castle::sync::scoped_lock guard(valset_lock_);
            while (valset_count_ > 0U)
            {
                valset_slot& slot = valset_slots_[valset_head_];
                const bool has_cb = static_cast<bool>(slot.on_complete);
                if (has_cb)
                {
                    cb = CASTLE_MOVE(slot.on_complete);
                }
                slot = valset_slot{};
                valset_head_ = (valset_head_ + 1U) % valset_queue_capacity;
                --valset_count_;
                if (has_cb)
                {
                    found = true;
                    break;
                }
            }
        }
        if (!found)
        {
            break;
        }
        cb(reason);
    }
}

void ubx_controller::update_running_flag() noexcept
{
    running_.store(sequence_.is_running() || active_valset_.active, castle::memory_order_release);
}

/** @brief Returns the inclusive start index in `desired_` for the current 64-key chunk. */
castle::size_type ubx_controller::chunk_begin() const noexcept
{
    return chunk_index_ * chunk_size;
}

/** @brief Returns the exclusive end index in `desired_` for the current 64-key chunk. */
castle::size_type ubx_controller::chunk_end() const noexcept
{
    const castle::size_type end = chunk_begin() + chunk_size;
    return (end < desired_.size()) ? end : desired_.size();
}

/** @brief Atomically updates `state_` with release memory ordering. */
void ubx_controller::set_state(data::sync_state state) noexcept
{
    state_.store(static_cast<uint8_t>(state), castle::memory_order_release);
}

/**
 * @brief Encodes typed UBX `message` into `frame_` and transmits it on `control_port`.
 *
 * @tparam Message Castle UBX message struct supported by `ubx::encode_message()`.
 * @param message Typed UBX message to serialize.
 * @return `ok` on successful encoding and UART write, or error status.
 */
template <typename Message>
castle::status ubx_controller::send(const Message& message) noexcept
{
    castle::size_type written = 0U;
    const castle::status encoded = ubx::encode_message(message, frame_.data(), frame_.size(), written);
    if (encoded != castle::status::ok)
    {
        return encoded;
    }
    return send_frame(written);
}

/**
 * @brief Emits an optional debug hex dump and writes `frame_[0 .. size)` to `control_port`.
 *
 * @param size Encoded UBX frame length in bytes.
 * @return Result of `transport_.write(control_port, ...)`.
 */
castle::status ubx_controller::send_frame(castle::size_type size) noexcept
{
    if (log::enabled(log::level::debug))
    {
        constexpr castle::size_type preview = 24U;
        const castle::size_type count = (size < preview) ? size : preview;
        char text[2U * preview] = {};
        castle::size_type written = 0U;
        static_cast<void>(castle::codecs::hex_encode(frame_.data(), count, text, sizeof(text), written));
        log::debug(tag, "TX port ", control_port, ": ", size, " bytes ", castle::dsa::string_view(text, written),
                   (size > preview) ? "..." : "");
    }
    return transport_.write(control_port, frame_.data(), size);
}

} // namespace hal
} // namespace gnss
