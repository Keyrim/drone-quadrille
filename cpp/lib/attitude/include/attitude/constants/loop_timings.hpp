#pragma once

#include <act_os/clock.hpp>

#include <chrono>
#include <cstdint>

namespace quadrille::attitude
{

/** @brief The longest time without a sample, or a change of state, of the IMU before the loop makes
 *         a turn all the same; on the logical clock */
inline constexpr act::os::Clock::duration BACKUP_PERIOD{std::chrono::milliseconds{10}};

/** @brief The rate of the turns that tell an attitude, one a sample of the IMU, in Hz */
inline constexpr std::uint16_t SAMPLE_HZ = 1000;

} // namespace quadrille::attitude
