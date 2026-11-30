#include "sim/services/gazebo_clock_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

#include <chrono>
#include <mutex>
#include <optional>
#include <system_error>
#include <thread>

namespace quadrille::sim
{

GazeboClockDriver::~GazeboClockDriver()
{
    // This class's own stop(): no class derives from it.
    GazeboClockDriver::stop();
}

void GazeboClockDriver::stop()
{
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = true;
    }
    m_wakeUp.notify_one();
    if (m_thread.joinable())
    {
        m_thread.join();
    }
}

bool GazeboClockDriver::init()
{
    return true;
}

GazeboClockDriver::StartResult GazeboClockDriver::start(time::AbsWakeUpListener &listener)
{
    if (m_thread.joinable())
    {
        return StartResult::OK;
    }
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = false;
    }
    // std::thread throws when the OS cannot make a thread (CPP-5): turned into a failure.
    try
    {
        m_thread = std::thread{[this, &listener] { run(listener); }};
    }
    catch (const std::system_error &)
    {
        return StartResult::NO_CONTEXT;
    }
    return StartResult::OK;
}

time::Duration GazeboClockDriver::now() const
{
    return time::Duration{m_now.load()};
}

void GazeboClockDriver::wakeUpAt(std::optional<time::Duration> deadline)
{
    // Called with the lock held: the thread looks at the new deadline.
    m_deadline = deadline;
    m_wakeUp.notify_one();
}

void GazeboClockDriver::lock()
{
    m_mutex.lock();
}

void GazeboClockDriver::unlock()
{
    m_mutex.unlock();
}

void GazeboClockDriver::onSimulatedTime(time::Duration simulatedTime)
{
    {
        const std::scoped_lock guard{m_mutex};
        if (m_hasTime && simulatedTime <= now())
        {
            return;
        }
        m_now.store(simulatedTime.count());
        m_hasTime = true;
    }
    m_wakeUp.notify_one();
    m_firstTime.notify_all();
}

bool GazeboClockDriver::waitForFirstTime(std::chrono::milliseconds timeout)
{
    std::unique_lock guard{m_mutex};
    return m_firstTime.wait_for(guard, timeout, [this] { return m_hasTime; });
}

void GazeboClockDriver::run(time::AbsWakeUpListener &listener)
{
    std::unique_lock guard{m_mutex};
    while (!m_stopping)
    {
        if (m_deadline.has_value() && now() >= *m_deadline)
        {
            m_deadline.reset();
            guard.unlock();
            listener.onWakeUp();
            guard.lock();
            continue;
        }
        m_wakeUp.wait(guard);
    }
}

} // namespace quadrille::sim
