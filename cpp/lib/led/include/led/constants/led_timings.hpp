#pragma once

#include <act_os/clock.hpp>

#include <chrono>

// The times of the sequences of a LED, on the system clock: told apart by eye.
namespace quadrille::led
{

/** @brief How long a flash of a group lasts */
inline constexpr act::os::Clock::duration FLASH{std::chrono::milliseconds{100}};

/** @brief How long the LED is off between two flashes of a group */
inline constexpr act::os::Clock::duration BETWEEN_FLASHES{std::chrono::milliseconds{200}};

/** @brief How long the LED is off after a group */
inline constexpr act::os::Clock::duration PAUSE{std::chrono::seconds{1}};

/** @brief How long a fast flash lasts */
inline constexpr act::os::Clock::duration FAST_FLASH{std::chrono::milliseconds{50}};

/** @brief How long the LED is off after a fast flash */
inline constexpr act::os::Clock::duration FAST_PAUSE{std::chrono::milliseconds{100}};

} // namespace quadrille::led
