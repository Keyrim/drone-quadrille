#include "telemetry/linux/thread_telemetry_driver.hpp"

#include "telemetry/services/abs_telemetry_driver_listener.hpp"

#include <mutex>
#include <system_error>
#include <thread>

namespace quadrille::telemetry
{

ThreadTelemetryDriver::~ThreadTelemetryDriver()
{
    // This class's own stop(): no class derives from it.
    ThreadTelemetryDriver::stop();
}

ThreadTelemetryDriver::StartResult ThreadTelemetryDriver::start(
    AbsTelemetryDriverListener &listener)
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

void ThreadTelemetryDriver::stop()
{
    if (!m_thread.joinable())
    {
        return;
    }
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = true;
    }
    m_wakeUp.notify_one();
    m_thread.join();
}

void ThreadTelemetryDriver::wakeUp()
{
    {
        const std::scoped_lock guard{m_mutex};
        m_pending = true;
    }
    m_wakeUp.notify_one();
}

void ThreadTelemetryDriver::lock()
{
    m_lock.lock();
}

void ThreadTelemetryDriver::unlock()
{
    m_lock.unlock();
}

void ThreadTelemetryDriver::run(AbsTelemetryDriverListener &listener)
{
    std::unique_lock guard{m_mutex};
    while (true)
    {
        m_wakeUp.wait(guard, [this] { return m_pending || m_stopping; });
        if (m_stopping)
        {
            return;
        }
        // The wake-ups of the call to come are counted from here: one that arrives during the
        // call makes one more call, and those before it make this one.
        m_pending = false;
        guard.unlock();
        listener.onWakeUp();
        guard.lock();
    }
}

} // namespace quadrille::telemetry
