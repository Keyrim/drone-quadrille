#include "sim/services/sim_manager.hpp"

#include "time/services/abs_clock_driver.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <gz/msgs/clock.pb.h>

#include <chrono>
#include <exception>
#include <mutex>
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

act::timer::AbsTimerManager &SimManager::logicalTimers()
{
    return m_logicalTimers;
}

void SimManager::stop()
{
    const std::scoped_lock guard{m_mutex};
    m_stopped = true;
}

void SimManager::onClock(const gz::msgs::Clock &clock)
{
    const auto simulatedTime = std::chrono::duration_cast<time::Duration>(
        std::chrono::seconds{clock.sim().sec()} + std::chrono::nanoseconds{clock.sim().nsec()});

    const std::scoped_lock guard{m_mutex};
    if (m_stopped)
    {
        return;
    }
    // The timers first: init() returns once the driver has the time, and the timers have it then.
    const act::os::Clock::time_point time{simulatedTime};
    if (!m_hasTime)
    {
        m_logicalTimers.setNow(time);
        m_hasTime = true;
    }
    else if (time > m_logicalTimers.now())
    {
        // The calls run here, with the lock held: a time that goes back is ignored, as the
        // driver does.
        m_logicalTimers.advance(time - m_logicalTimers.now());
    }
    m_clockDriver.onSimulatedTime(simulatedTime);
}

} // namespace quadrille::sim
