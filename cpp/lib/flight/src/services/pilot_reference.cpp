#include "flight/services/pilot_reference.hpp"

#include "attitude/services/attitude_manager.hpp"
#include "flight/types/flight_mode.hpp"
#include "flight/utilities/setpoint_of.hpp"
#include "rc/models/rc_sticks.hpp"

#include <mutex>
#include <optional>

namespace quadrille::flight
{

PilotReference::PilotReference(attitude::AttitudeManager &attitude)
    : m_attitude(attitude)
{
}

bool PilotReference::init()
{
    return true;
}

// Each call gives its setpoint with the mutex held. Given once it is free, one made in a mode could
// come after the start of another, and stay until the next frame.

void PilotReference::take(const rc::RcSticks &sticks)
{
    const std::lock_guard lock{m_mutex};
    m_sticks = sticks;
    give();
}

void PilotReference::start(FlightMode mode)
{
    const std::lock_guard lock{m_mutex};
    m_mode = mode;
    give();
}

void PilotReference::stop()
{
    const std::lock_guard lock{m_mutex};
    m_mode.reset();
}

std::optional<FlightMode> PilotReference::mode() const
{
    const std::lock_guard lock{m_mutex};
    return m_mode;
}

void PilotReference::give()
{
    if (!m_mode.has_value())
    {
        return;
    }
    switch (*m_mode)
    {
        case FlightMode::ACRO:
            m_attitude.setSetpoint(setpointOf(m_sticks));
            break;
        case FlightMode::ANGLE:
            m_attitude.setSetpoint(angleSetpointOf(m_sticks));
            break;
    }
}

} // namespace quadrille::flight
