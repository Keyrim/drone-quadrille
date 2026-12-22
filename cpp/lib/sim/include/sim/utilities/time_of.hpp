#pragma once

#include <act_os/clock.hpp>
#include <gz/msgs/time.pb.h>

namespace quadrille::sim
{

/**
 * @brief Get a simulated time of Gazebo as a time of the logical clock
 * @param time The time in a message of Gazebo
 * @return The same time, in the microseconds of the clock
 */
[[nodiscard]] act::os::Clock::time_point timeOf(const gz::msgs::Time &time);

} // namespace quadrille::sim
