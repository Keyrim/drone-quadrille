#include "time/services/scheduled_call.hpp"

#include "time/services/clock_service.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::time::detail
{

ScheduledCall::ScheduledCall(ClockService &service, Callback callback)
    : m_service(service),
      m_callback(callback)
{
}

ScheduledCall::~ScheduledCall()
{
    m_service.disarm(*this);
}

void ScheduledCall::arm(Duration delay, Duration period)
{
    m_service.arm(*this, delay, period);
}

void ScheduledCall::disarm()
{
    m_service.disarm(*this);
}

bool ScheduledCall::isArmed() const
{
    return m_service.isArmed(*this);
}

std::uint32_t ScheduledCall::missedPeriods() const
{
    return m_service.missedPeriods(*this);
}

} // namespace quadrille::time::detail
