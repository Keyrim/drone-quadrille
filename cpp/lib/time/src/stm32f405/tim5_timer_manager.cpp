#include "time/stm32f405/tim5_timer_manager.hpp"

#include "time/stm32f405/tim5_counter.hpp"

#include <act_os/clock.hpp>
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <cstdint>

namespace quadrille::time
{

namespace
{

    /** @brief How far the real time can be ahead of the counter: one of its ticks */
    constexpr act::os::Clock::duration PRECISION{1};

} // namespace

Tim5TimerManager::Tim5TimerManager(Tim5Counter &counter, Tim5Counter::Channel channel)
    : act::timer::AbsTimerManager(PRECISION),
      m_counter(counter),
      m_channel(channel)
{
}

void Tim5TimerManager::start(const act::os::ThreadConfig &config)
{
    m_counter.start();
    m_counter.attach(m_channel, *this);
    m_thread.start(config, [this] { run(); });
}

act::os::Clock::time_point Tim5TimerManager::readClock() const
{
    return act::os::Clock::time_point{m_counter.now()};
}

void Tim5TimerManager::wake()
{
    m_notification.notify();
}

bool Tim5TimerManager::isPassThread() const
{
    return m_thread.isCurrent();
}

void Tim5TimerManager::onCompare()
{
    m_notification.notify();
}

void Tim5TimerManager::run()
{
    for (;;)
    {
        m_notification.wait();
        for (;;)
        {
            runDue();
            // A start after this read wakes the thread, and its wait then returns at once.
            const act::os::Clock::time_point next = nextDeadline();
            if (next == act::os::Clock::time_point::max())
            {
                // No timer runs: the channel is left as it is. It still matches once per turn of
                // the counter, about 71 minutes, and that pass finds nothing to call.
                break;
            }
            // The channel compares the low 32 bits: a deadline more than 71 minutes ahead matches
            // early, and the pass, finding nothing due, arms it again.
            m_counter.armCompare(m_channel,
                                 static_cast<std::uint32_t>(next.time_since_epoch().count()));
            // A deadline already passed when armed never matches before a turn of the counter:
            // another pass at once.
            if (readClock() < next)
            {
                break;
            }
        }
    }
}

} // namespace quadrille::time
