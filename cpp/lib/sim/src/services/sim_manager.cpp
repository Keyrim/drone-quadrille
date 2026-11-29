#include "sim/services/sim_manager.hpp"

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <gz/msgs/clock.pb.h>

#include <chrono>
#include <exception>
#include <string>
#include <utility>

namespace quadrille::sim
{

SimManager::SimManager(std::string clockTopic)
    : m_clockTopic(std::move(clockTopic))
{
}

bool SimManager::init()
{
    if (!m_clockDriver.init())
    {
        return false;
    }
    // gz-transport may throw (CPP-5): turned into a failure.
    try
    {
        return m_node.Subscribe(m_clockTopic, &SimManager::onClock, this);
    }
    catch (const std::exception &)
    {
        return false;
    }
}

time::AbsClockDriver &SimManager::logicalClockDriver()
{
    return m_clockDriver;
}

void SimManager::onClock(const gz::msgs::Clock &clock)
{
    const auto simulatedTime =
        std::chrono::seconds{clock.sim().sec()} + std::chrono::nanoseconds{clock.sim().nsec()};
    m_clockDriver.onSimulatedTime(std::chrono::duration_cast<time::Duration>(simulatedTime));
}

} // namespace quadrille::sim
