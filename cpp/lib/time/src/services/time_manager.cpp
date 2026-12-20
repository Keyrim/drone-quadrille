#include "time/services/time_manager.hpp"

#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>

#include <atomic>
#include <optional>

namespace quadrille::time
{

bool TimeManager::init()
{
    return true;
}

DisplayTime TimeManager::toDisplayTime(act::os::Clock::time_point systemTime) const
{
    if (m_displayOffsetState.load(std::memory_order_acquire) != OffsetState::KNOWN)
    {
        return DisplayTime{systemTime.time_since_epoch()};
    }
    return DisplayTime{systemTime.time_since_epoch() + m_displayOffset};
}

void TimeManager::setDisplayOffset(act::os::Clock::duration offset)
{
    OffsetState expected = OffsetState::UNKNOWN;
    if (!m_displayOffsetState.compare_exchange_strong(expected, OffsetState::WRITING))
    {
        return;
    }
    m_displayOffset = offset;
    m_displayOffsetState.store(OffsetState::KNOWN, std::memory_order_release);
}

std::optional<act::os::Clock::duration> TimeManager::displayOffset() const
{
    if (m_displayOffsetState.load(std::memory_order_acquire) != OffsetState::KNOWN)
    {
        return std::nullopt;
    }
    return m_displayOffset;
}

} // namespace quadrille::time
