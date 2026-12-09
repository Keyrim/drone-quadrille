#include "datalink/linux/thread_datalink_driver.hpp"

#include "datalink/services/abs_datalink_driver_listener.hpp"

#include <mutex>
#include <system_error>
#include <thread>

namespace quadrille::datalink
{

ThreadDatalinkDriver::~ThreadDatalinkDriver()
{
    // This class's own stop(): no class derives from it.
    ThreadDatalinkDriver::stop();
}

ThreadDatalinkDriver::StartResult ThreadDatalinkDriver::start(AbsDatalinkDriverListener &listener)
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

void ThreadDatalinkDriver::stop()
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

void ThreadDatalinkDriver::wakeUp()
{
    {
        const std::scoped_lock guard{m_mutex};
        m_pending = true;
    }
    m_wakeUp.notify_one();
}

void ThreadDatalinkDriver::lock()
{
    m_lock.lock();
}

void ThreadDatalinkDriver::unlock()
{
    m_lock.unlock();
}

void ThreadDatalinkDriver::run(AbsDatalinkDriverListener &listener)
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

} // namespace quadrille::datalink
