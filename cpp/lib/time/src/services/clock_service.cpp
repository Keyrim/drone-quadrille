#include "time/services/clock_service.hpp"

#include "time/services/abs_clock_driver.hpp"
#include "time/services/scheduled_call.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>

namespace quadrille::time
{

namespace
{

    /** @brief Holds the lock of a clock driver for its scope */
    class DriverLock
    {
      public:
        explicit DriverLock(AbsClockDriver &driver)
            : m_driver(driver)
        {
            m_driver.lock();
        }
        ~DriverLock()
        {
            m_driver.unlock();
        }

        DriverLock(const DriverLock &) = delete;
        DriverLock(DriverLock &&) = delete;
        DriverLock &operator=(const DriverLock &) = delete;
        DriverLock &operator=(DriverLock &&) = delete;

      private:
        AbsClockDriver &m_driver;
    };

    /** @brief Add a duration to a time, kept within the range of the clock */
    Duration saturatingAdd(Duration time, Duration step)
    {
        constexpr Duration max = Duration::max();
        constexpr Duration min = Duration::min();
        if (step > Duration::zero() && time > max - step)
        {
            return max;
        }
        if (step < Duration::zero() && time < min - step)
        {
            return min;
        }
        return time + step;
    }

} // namespace

ClockService::ClockService(AbsClockDriver &driver)
    : m_driver(driver)
{
}

ClockService::~ClockService()
{
    m_driver.stop();
}

bool ClockService::init()
{
    return m_driver.start(*this) == AbsClockDriver::StartResult::OK;
}

Duration ClockService::now() const
{
    return m_driver.now();
}

void ClockService::arm(detail::ScheduledCall &call, Duration delay, Duration period)
{
    const DriverLock lock{m_driver};
    remove(call);
    call.m_deadline = saturatingAdd(m_driver.now(), delay);
    call.m_period = period;
    call.m_missedPeriods = 0;
    insert(call);
    updateWakeUp();
}

void ClockService::disarm(detail::ScheduledCall &call)
{
    const DriverLock lock{m_driver};
    remove(call);
    updateWakeUp();
}

bool ClockService::isArmed(const detail::ScheduledCall &call) const
{
    const DriverLock lock{m_driver};
    return call.m_armed;
}

std::uint32_t ClockService::missedPeriods(const detail::ScheduledCall &call) const
{
    const DriverLock lock{m_driver};
    return call.m_missedPeriods;
}

void ClockService::onWakeUp()
{
    // The lock is released around each call: the method called may arm or disarm a call, its
    // own included.
    for (;;)
    {
        std::optional<detail::Callback> callback;
        {
            const DriverLock lock{m_driver};
            callback = popDue(m_driver.now());
            if (!callback.has_value())
            {
                updateWakeUp();
                return;
            }
        }
        (*callback)();
    }
}

void ClockService::insert(detail::ScheduledCall &call)
{
    detail::ScheduledCall **link = &m_first;
    // After the calls of the same deadline: those armed first are made first.
    while (*link != nullptr && (*link)->m_deadline <= call.m_deadline)
    {
        link = &(*link)->m_next;
    }
    call.m_next = *link;
    *link = &call;
    call.m_armed = true;
}

void ClockService::remove(detail::ScheduledCall &call)
{
    if (!call.m_armed)
    {
        return;
    }
    detail::ScheduledCall **link = &m_first;
    while (*link != &call)
    {
        link = &(*link)->m_next;
    }
    *link = call.m_next;
    call.m_next = nullptr;
    call.m_armed = false;
}

void ClockService::updateWakeUp()
{
    m_driver.wakeUpAt(m_first == nullptr ? std::nullopt : std::optional{m_first->m_deadline});
}

std::optional<detail::Callback> ClockService::popDue(Duration now)
{
    detail::ScheduledCall *call = m_first;
    if (call == nullptr || call->m_deadline > now)
    {
        return std::nullopt;
    }
    remove(*call);
    if (call->m_period > Duration::zero())
    {
        // Fixed rate: the next deadline is the first one still ahead, the others are missed.
        const Duration::rep late = (now - call->m_deadline) / call->m_period;
        const Duration::rep maxMissed =
            std::numeric_limits<std::uint32_t>::max() - call->m_missedPeriods;
        call->m_missedPeriods += static_cast<std::uint32_t>(std::min(late, maxMissed));
        // The next deadline; past the end of the clock, the end, which is never reached.
        const Duration::rep periodsToNext = late + 1;
        if (periodsToNext > (Duration::max() - call->m_deadline) / call->m_period)
        {
            call->m_deadline = Duration::max();
        }
        else
        {
            call->m_deadline += call->m_period * periodsToNext;
        }
        insert(*call);
    }
    return call->m_callback;
}

} // namespace quadrille::time
