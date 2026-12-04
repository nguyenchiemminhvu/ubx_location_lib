/**
 * @file reset_line.hpp
 * @brief RESET_N line of the receiver, driven through castle::io::gpio (sysfs value file).
 *
 * The line is never touched at start-up: only recovery level 3 drives it. The pulse polarity is
 * configurable (`recovery_config::reset_assert_high`, default: write 1, then 0).
 */
#ifndef GNSS_HAL_RESET_LINE_HPP
#define GNSS_HAL_RESET_LINE_HPP

#include "gnss/config/service_config.hpp"
#include "gnss/core/component.hpp"

#include "castle/core/config.hpp"
#include "castle/core/status.hpp"
#if CASTLE_USING_ZEPHYR && defined(CONFIG_GPIO)
    #if !defined(CASTLE_EXT_ENABLE_GPIO_ZEPHYR)
        /** @brief Enables the Zephyr kernel GPIO backend inside `castle_ext/io/gpio`. */
        #define CASTLE_EXT_ENABLE_GPIO_ZEPHYR 1
    #endif
    #include "castle_ext/io/gpio/backends/zephyr.hpp"
#elif !CASTLE_USING_ZEPHYR
    #include "castle_ext/io/gpio/backends/linux_file.hpp"
#endif
#include "castle_ext/io/gpio/gpio.hpp"

namespace gnss
{
namespace hal
{

/**
 * @brief Hardware `RESET_N` GPIO line driver component used exclusively by Level-3 recovery.
 *
 * Leaves the physical pin untouched during normal startup (`init()` only binds/configures the
 * deasserted output handle) and exposes `assert_reset()` / `release_reset()` honoring
 * `recovery_config::reset_assert_high`.
 */
class reset_line final : public core::component<reset_line>
{
public:
    /**
     * @brief Constructs the reset-line wrapper bound to `config`.
     *
     * @param config Recovery configuration specifying `chip_control_enabled`, `reset_gpio`, and polarity.
     */
    explicit reset_line(const config::recovery_config& config) noexcept;

    /**
     * @brief Binds the platform GPIO backend (Linux sysfs file or Zephyr devicetree GPIO) and marks
     *        `ready_` when available.
     *
     * @return Always `castle::status::ok` (missing GPIO logs a warning and disables L3 reset).
     */
    castle::status init() noexcept;
    /**
     * @brief Marks the component suspended without toggling `RESET_N`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status suspend() noexcept;
    /**
     * @brief Marks the component active again after `suspend()`.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status resume() noexcept;
    /**
     * @brief Marks the component stopped during teardown.
     *
     * @return Always `castle::status::ok`.
     */
    castle::status shutdown() noexcept;

    /**
     * @brief Returns whether a valid `RESET_N` GPIO endpoint is configured and chip control is enabled.
     *
     * @return `true` if `assert_reset()` / `release_reset()` can drive the pin; `false` otherwise.
     */
    bool available() const noexcept;
    /**
     * @brief Drives `RESET_N` to its active reset level (`low` by default, `high` if `reset_assert_high`).
     *
     * @return `ok` on success, `not_configured` if unavailable/disabled, or GPIO write error status.
     */
    castle::status assert_reset() noexcept;
    /**
     * @brief Drives `RESET_N` back to its inactive (deasserted) level so the receiver boots.
     *
     * @return `ok` on success, `not_configured` if unavailable/disabled, or GPIO write error status.
     */
    castle::status release_reset() noexcept;

private:
#if CASTLE_USING_ZEPHYR && defined(CONFIG_GPIO)
    /** @brief Zephyr kernel GPIO pin wrapper type. */
    using pin_type = castle::io::gpio::pin<castle::io::gpio::zephyr::backend>;
#elif !CASTLE_USING_ZEPHYR
    /** @brief Embedded Linux sysfs `value`-file GPIO pin wrapper type. */
    using pin_type = castle::io::gpio::pin<castle::io::gpio::linux_file::backend>;
#endif

    /** @brief Returns the logical GPIO level corresponding to an asserted reset state. */
    castle::io::gpio::level asserted_level() const noexcept;

    /** @brief Borrowed recovery configuration node (must outlive `pin_`'s borrowed C-string path). */
    const config::recovery_config& config_;
#if (CASTLE_USING_ZEPHYR && defined(CONFIG_GPIO)) || !CASTLE_USING_ZEPHYR
    /** @brief Underlying Castle GPIO pin handle. */
    pin_type pin_{};
#endif
    /** @brief True when `pin_` was configured with a non-empty GPIO path/spec and chip control is on. */
    bool ready_ = false;
};
} // namespace hal
} // namespace gnss

#endif // GNSS_HAL_RESET_LINE_HPP
