#pragma once

#include "time/types/clocks.hpp"

#include <chrono>
#include <cstdint>

namespace quadrille::baro
{

/** @brief The time between two reads while measuring: 50 Hz; on the logical clock */
inline constexpr time::Duration READ_PERIOD{std::chrono::milliseconds{20}};

/** @brief The number of failed reads in a row that lose the barometer */
inline constexpr std::uint32_t READ_FAILURES{5};

/** @brief The time between the loss of the barometer and the next probe; on the system clock */
inline constexpr time::Duration RETRY_DELAY{std::chrono::milliseconds{100}};

/** @brief The longest time a step may take; on the system clock */
inline constexpr time::Duration STEP_DEADLINE{std::chrono::milliseconds{5}};

} // namespace quadrille::baro
