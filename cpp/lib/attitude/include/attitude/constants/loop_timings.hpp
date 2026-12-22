#pragma once

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::attitude
{

/** @brief The longest time without a sample, or a change of state, of the IMU before the loop makes
 *         a turn all the same; on the logical clock */
inline constexpr act::os::Clock::duration BACKUP_PERIOD{std::chrono::milliseconds{10}};

} // namespace quadrille::attitude
