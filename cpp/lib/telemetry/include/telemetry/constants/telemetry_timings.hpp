#pragma once

#include "time/types/clocks.hpp"

#include <chrono>

namespace quadrille::telemetry
{

/** @brief The time between two passes of the thread of telemetry; on the system clock */
inline constexpr time::Duration TELEMETRY_PERIOD{std::chrono::milliseconds{10}};

/** @brief The longest time a record waits before it is sent; on the system clock */
inline constexpr time::Duration FLUSH_PERIOD{std::chrono::milliseconds{100}};

/** @brief The time between two warnings of the samples lost; on the system clock */
inline constexpr time::Duration LOST_WARNING_PERIOD{std::chrono::seconds{1}};

/** @brief The time of the drone a row waits on the ground for the rows that come before it */
inline constexpr time::Duration REORDER_WINDOW{std::chrono::seconds{2}};

/** @brief The time between two reads of the configuration file; real time of the laptop */
inline constexpr time::Duration CONFIG_POLL_PERIOD{std::chrono::milliseconds{400}};

} // namespace quadrille::telemetry
