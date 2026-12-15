#pragma once

#include "time/types/clocks.hpp"

#include <chrono>
#include <cstdint>

namespace quadrille::imu
{

/** @brief The longest time without a data ready while measuring; on the logical clock */
inline constexpr time::Duration WATCHDOG{std::chrono::milliseconds{10}};

/** @brief The number of failed reads in a row that lose the IMU */
inline constexpr std::uint32_t READ_FAILURES{3};

/** @brief The time between the loss of the IMU and the next probe; on the system clock */
inline constexpr time::Duration RETRY_DELAY{std::chrono::milliseconds{100}};

/** @brief The longest time a step may take; on the system clock */
inline constexpr time::Duration STEP_DEADLINE{std::chrono::milliseconds{5}};

} // namespace quadrille::imu
