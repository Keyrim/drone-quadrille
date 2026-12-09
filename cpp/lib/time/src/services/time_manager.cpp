#include "time/services/time_manager.hpp"

#include "time/types/clocks.hpp"

#include <atomic>
#include <optional>

namespace quadrille::time
{

TimeManager::TimeManager(AbsClockDriver &systemDriver, AbsClockDriver &logicalDriver)
    : m_systemService(systemDriver),
      m_logicalService(logicalDriver)
{
}

bool TimeManager::init()
{
    // Both are tried, so a caller sees every clock that failed.
    const bool systemStarted = m_systemService.init();
    const bool logicalStarted = m_logicalService.init();
    return systemStarted && logicalStarted;
}

DisplayTime TimeManager::toDisplayTime(TimePoint<SystemClock> time) const
{
    if (m_displayOffsetState.load(std::memory_order_acquire) != OffsetState::KNOWN)
    {
        return DisplayTime{time.time_since_epoch()};
    }
    return DisplayTime{time.time_since_epoch() + m_displayOffset};
}

void TimeManager::setDisplayOffset(Duration offset)
{
    OffsetState expected = OffsetState::UNKNOWN;
    if (!m_displayOffsetState.compare_exchange_strong(expected, OffsetState::WRITING))
    {
        return;
    }
    m_displayOffset = offset;
    m_displayOffsetState.store(OffsetState::KNOWN, std::memory_order_release);
}

std::optional<Duration> TimeManager::displayOffset() const
{
    if (m_displayOffsetState.load(std::memory_order_acquire) != OffsetState::KNOWN)
    {
        return std::nullopt;
    }
    return m_displayOffset;
}

} // namespace quadrille::time
