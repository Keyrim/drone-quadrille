#include "sim/services/sim_manager.hpp"

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <gz/msgs/clock.pb.h>

#include <chrono>
#include <exception>
#include <optional>
#include <string>
#include <utility>

namespace quadrille::sim
{

SimManager::SimManager(std::string clockTopic, std::chrono::milliseconds firstClockTimeout)
    : m_clockTopic(std::move(clockTopic)),
      m_firstClockTimeout(firstClockTimeout)
{
}

bool SimManager::init()
{
    if (!m_clockDriver.init())
    {
        return false;
    }
    // gz-transport may throw, from the making of the node on (CPP-5): turned into a failure.
    try
    {
        m_node.emplace();
        if (!m_node->Subscribe(m_clockTopic, &SimManager::onClock, this))
        {
            return false;
        }
    }
    catch (const std::exception &)
    {
        return false;
    }
    // The logical clock is known before anything is armed on it.
    return m_clockDriver.waitForFirstTime(m_firstClockTimeout);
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
