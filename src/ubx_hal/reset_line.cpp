/**
 * @file reset_line.cpp
 * @brief Linux sysfs and Zephyr GPIO implementation of the receiver `RESET_N` pin (`hal::reset_line`).
 */
#include "gnss/ubx_hal/reset_line.hpp"

#include "gnss/common/log.hpp"
#if CASTLE_USING_ZEPHYR
    #include <zephyr/devicetree.h>
#endif

namespace gnss
{
namespace hal
{

namespace
{

/** @brief Log subsystem tag for hardware `RESET_N` GPIO operations. */
constexpr const char* tag = "reset";

} // namespace

/**
 * @details Binds `config_` with `ready_ = false` until `init()` configures the platform GPIO handle.
 */
reset_line::reset_line(const config::recovery_config& config) noexcept
    : config_(config)
{
}

/**
 * @brief Binds the GPIO backend without pulsing `RESET_N` and logs whether Level-3 reset is available.
 *
 * @return Always `castle::status::ok`.
 */
castle::status reset_line::init() noexcept
{
    if (!config_.chip_control_enabled)
    {
        ready_ = false;
        log::info(tag, "chip control disabled: RESET_N unavailable");
        static_cast<void>(lifecycle_.activate());
        return castle::status::ok;
    }
#if CASTLE_USING_ZEPHYR
    ready_ = false;
    #if defined(CONFIG_GPIO) && DT_HAS_CHOSEN(zephyr_gnss_reset) \
        && DT_NODE_HAS_PROP(DT_CHOSEN(zephyr_gnss_reset), gpios)
    if (!config_.reset_gpio.empty())
    {
        const gpio_dt_spec spec = GPIO_DT_SPEC_GET(DT_CHOSEN(zephyr_gnss_reset), gpios);
        pin_.reset(spec);
        castle::io::gpio::pin_config out_cfg{};
        out_cfg.dir = castle::io::gpio::direction::output;
        out_cfg.initial_valid = true;
        // Configure the pin in its deasserted (inactive) level so `init()` never glitches RESET_N.
        out_cfg.initial = castle::io::gpio::invert(asserted_level());
        ready_ = (pin_.configure(out_cfg) == castle::status::ok);
    }
    #endif
#else
    // The handle borrows the path; recovery_config outlives this component.
    pin_.reset(castle::io::gpio::linux_file::pin_handle(config_.reset_gpio.c_str(), false));
    ready_ = !config_.reset_gpio.empty();
#endif
    if (available())
    {
        log::info(tag, "RESET_N ", config_.reset_gpio, " (pulse ", config_.reset_assert_high ? "1->0" : "0->1",
                  ", ", config_.reset_pulse.count(), " ms)");
    }
    else
    {
        log::warning(tag, "no RESET_N GPIO configured: recovery level 3 unavailable");
    }
    static_cast<void>(lifecycle_.activate());
    return castle::status::ok;
}

/** @brief Transitions lifecycle to `suspended`. */
castle::status reset_line::suspend() noexcept
{
    static_cast<void>(lifecycle_.suspend());
    return castle::status::ok;
}

/** @brief Transitions lifecycle from `suspended` back to `active`. */
castle::status reset_line::resume() noexcept
{
    static_cast<void>(lifecycle_.resume());
    return castle::status::ok;
}

/** @brief Transitions lifecycle to `stopped`. */
castle::status reset_line::shutdown() noexcept
{
    static_cast<void>(lifecycle_.stop());
    return castle::status::ok;
}

/** @brief Returns `true` when `RESET_N` was configured and is ready for Level-3 recovery. */
bool reset_line::available() const noexcept
{
    return ready_;
}

/**
 * @brief Drives `RESET_N` to its active assertion level (`low` when active-low, `high` when `reset_assert_high`).
 *
 * @return `ok` on success, `not_configured` if unavailable/disabled, or GPIO write error status.
 */
castle::status reset_line::assert_reset() noexcept
{
    if (!config_.chip_control_enabled || !available())
    {
        return castle::status::not_configured;
    }
#if CASTLE_USING_ZEPHYR && defined(CONFIG_GPIO)
    const castle::status result = pin_.write_raw(asserted_level());
#elif !CASTLE_USING_ZEPHYR
    const castle::status result = pin_.write(asserted_level());
#else
    const castle::status result = castle::status::not_configured;
#endif
    if (result == castle::status::ok)
    {
        log::info(tag, "RESET_N asserted");
    }
    else
    {
        log::error(tag, "RESET_N assert failed: ", log::to_string(result));
    }
    return result;
}

/**
 * @brief Drives `RESET_N` to its inactive (deasserted) level to release the receiver from reset.
 *
 * @return `ok` on success, `not_configured` if unavailable/disabled, or GPIO write error status.
 */
castle::status reset_line::release_reset() noexcept
{
    if (!config_.chip_control_enabled || !available())
    {
        return castle::status::not_configured;
    }
#if CASTLE_USING_ZEPHYR && defined(CONFIG_GPIO)
    const castle::status result = pin_.write_raw(castle::io::gpio::invert(asserted_level()));
#elif !CASTLE_USING_ZEPHYR
    const castle::status result = pin_.write(castle::io::gpio::invert(asserted_level()));
#else
    const castle::status result = castle::status::not_configured;
#endif
    if (result == castle::status::ok)
    {
        log::info(tag, "RESET_N released");
    }
    else
    {
        log::error(tag, "RESET_N release failed: ", log::to_string(result));
    }
    return result;
}

/**
 * @brief Computes the GPIO electrical level that asserts hardware reset according to `reset_assert_high`.
 *
 * @return `level::high` if active-high, else `level::low`.
 */
castle::io::gpio::level reset_line::asserted_level() const noexcept
{
    return config_.reset_assert_high ? castle::io::gpio::level::high : castle::io::gpio::level::low;
}

} // namespace hal
} // namespace gnss
