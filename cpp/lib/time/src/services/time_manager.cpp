#include "time/services/time_manager.hpp"

#include "time/types/clocks.hpp"

#include <atomic>

namespace quadrille::time
{

TimeManager::TimeManager(AbsClockDriver &systemDriver, AbsClockDriver &logicalDriver)
    : m_systemService(systemDriver),
      m_logicalService(logicalDriver)
{
}

bool TimeManager::init()
{
    // Both are tried: a failure is logged by the driver that detects it (CPP-18).
    const bool systemStarted = m_systemService.init();
    const bool logicalStarted = m_logicalService.init();
    return systemStarted && logicalStarted;
}

DisplayTime TimeManager::toDisplayTime(TimePoint<SystemClock> time) const
{
    const Duration offset{m_displayOffset.load(std::memory_order_relaxed)};
    return DisplayTime{time.time_since_epoch() + offset};
}

void TimeManager::setDisplayOffset(Duration offset)
{
    m_displayOffset.store(offset.count(), std::memory_order_relaxed);
}

} // namespace quadrille::time
