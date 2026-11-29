#include "time/linux/steady_clock_driver.hpp"

#include "time/services/abs_wake_up_listener.hpp"
#include "time/types/clocks.hpp"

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

SteadyClockDriver::~SteadyClockDriver()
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

bool SteadyClockDriver::start(AbsWakeUpListener &listener)
{
    if (m_thread.joinable())
    {
        return true;
    }
    // std::thread throws when the OS cannot make a thread (CPP-5): turned into a failure.
    try
    {
        m_thread = std::thread{[this, &listener] { run(listener); }};
    }
    catch (const std::system_error &)
    {
        return false;
    }
    return true;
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
        const Duration deadline = *m_deadline;
        if (now() < deadline)
        {
            m_wakeUp.wait_until(guard, m_start + deadline);
            continue;
        }
        m_deadline.reset();
        guard.unlock();
        listener.onWakeUp();
        guard.lock();
    }
}

} // namespace quadrille::time
