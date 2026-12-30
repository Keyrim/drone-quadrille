#pragma once

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::telemetry
{

/** @brief The time between two passes of the thread of telemetry; on the system clock */
inline constexpr act::os::Clock::duration TELEMETRY_PERIOD{std::chrono::milliseconds{10}};

/** @brief The longest time a block of samples waits to be full before it is sent, while the uplink
 *         is not behind; on the system clock */
inline constexpr act::os::Clock::duration FLUSH_PERIOD{std::chrono::milliseconds{100}};

/** @brief The time between two warnings of the samples lost; on the system clock */
inline constexpr act::os::Clock::duration LOST_WARNING_PERIOD{std::chrono::seconds{1}};

/** @brief The time of the drone a row waits on the ground for the rows that come before it */
inline constexpr act::os::Clock::duration REORDER_WINDOW{std::chrono::seconds{2}};

/** @brief The time between two reads of the configuration file; on the system clock of the
 *         laptop */
inline constexpr act::os::Clock::duration CONFIG_POLL_PERIOD{std::chrono::milliseconds{400}};

} // namespace quadrille::telemetry
