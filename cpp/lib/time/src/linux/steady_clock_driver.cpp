#include "time/linux/steady_clock_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <chrono>
#include <mutex>
#include <optional>
#include <system_error>

namespace quadrille::time
{

SteadyClockDriver::SteadyClockDriver()
    : m_start(std::chrono::steady_clock::now())
{
}

namespace
{

    /** @brief The longest wait of the thread before it looks at the time again: a far deadline
     *         is not converted to the nanoseconds of the OS, where it would overflow */
    constexpr Duration MAX_WAIT = std::chrono::hours{1};

} // namespace

SteadyClockDriver::~SteadyClockDriver()
{
    // This class's own stop(): no class derives from it.
    SteadyClockDriver::stop();
}

void SteadyClockDriver::stop()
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

SteadyClockDriver::StartResult SteadyClockDriver::start(AbsWakeUpListener &listener)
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

Duration SteadyClockDriver::now() const
{
    return std::chrono::duration_cast<Duration>(std::chrono::steady_clock::now() - m_start);
}

void SteadyClockDriver::wakeUpAt(std::optional<Duration> deadline)
{
    // Called with the lock held, by the thread or by another: the thread waits again with the
    // new deadline.
    m_deadline = deadline;
    m_wakeUp.notify_one();
}

void SteadyClockDriver::lock()
{
    m_mutex.lock();
}

void SteadyClockDriver::unlock()
{
    m_mutex.unlock();
}

Duration SteadyClockDriver::displayOffsetFromOs() const
{
    const auto unixNow = std::chrono::system_clock::now().time_since_epoch();
    return std::chrono::duration_cast<Duration>(unixNow) - now();
}

void SteadyClockDriver::run(AbsWakeUpListener &listener)
{
    std::unique_lock guard{m_mutex};
    while (!m_stopping)
    {
        if (!m_deadline.has_value())
        {
            m_wakeUp.wait(guard);
            continue;
        }
        const Duration current = now();
        if (*m_deadline > current)
        {
            m_wakeUp.wait_for(guard, std::min(*m_deadline - current, MAX_WAIT));
            continue;
        }
        m_deadline.reset();
        guard.unlock();
        listener.onWakeUp();
        guard.lock();
    }
}

} // namespace quadrille::time
