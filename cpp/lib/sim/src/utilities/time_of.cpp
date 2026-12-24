#include "sim/utilities/time_of.hpp"

#include <act_os/clock.hpp>
#include <gz/msgs/time.pb.h>

#include <chrono>

namespace quadrille::sim
{

act::os::Clock::time_point timeOf(const gz::msgs::Time &time)
{
    return act::os::Clock::time_point{std::chrono::duration_cast<act::os::Clock::duration>(
        std::chrono::seconds{time.sec()} + std::chrono::nanoseconds{time.nsec()})};
}

} // namespace quadrille::sim
