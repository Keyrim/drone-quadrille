#pragma once

#include <act_os/clock.hpp>
#include <gz/msgs/time.pb.h>

#include <chrono>

namespace quadrille::sim
{

/**
 * @brief Get a simulated time of Gazebo as a time of the logical clock
 * @param time The time in a message of Gazebo
 * @return The same time, cut to the microseconds of the clock
 */
[[nodiscard]] inline act::os::Clock::time_point timeOf(const gz::msgs::Time &time)
{
    return act::os::Clock::time_point{std::chrono::duration_cast<act::os::Clock::duration>(
        std::chrono::seconds{time.sec()} + std::chrono::nanoseconds{time.nsec()})};
}

} // namespace quadrille::sim
