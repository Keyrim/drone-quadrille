#include "flight/services/flight_inbox.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/types/flight_event.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/types/rc_state.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>

#include <atomic>
#include <optional>

namespace quadrille::flight
{

FlightInbox::FlightInbox(const motor::MotorManager &motor,
                         act::ao::AbsActiveObject<FlightEvent> &events)
    : m_motor(motor),
      m_events(events)
{
}

bool FlightInbox::onRcSwitches(const rc::RcSwitchesData &data)
{
    if (data.state != rc::RcState::RECEIVING || !data.switches.has_value())
    {
        // Forgotten: the switches may have moved while no frame came.
        m_lastSwitches.reset();
        post(FlightLink{.time = data.time, .state = data.state});
        return true;
    }
    if (!hasValue(*data.switches))
    {
        return false;
    }
    m_lastSwitches = data.switches;
    post(FlightSwitches{.time = data.time, .switches = *data.switches});
    return true;
}

void FlightInbox::onAttitude(const attitude::AttitudeData &data)
{
    if (data.state != attitude::AttitudeState::READY)
    {
        // Before the wake-up, which has it read.
        m_wasAttitudeLost.store(true);
    }
    bool hasChanged = data.state != m_lastState;
    m_lastState = data.state;

    const bool isArmed = m_isArmed.load();
    std::optional<bool> isLevel;
    if (!isArmed)
    {
        // As the arming looks at it. In flight, the tilt cuts nothing, and is not calculated: the
        // first one after a flight is a change, whatever it is.
        isLevel =
            data.orientation.has_value() && attitude::tiltOf(*data.orientation) < ARMING_TILT_LIMIT;
        hasChanged = hasChanged || isLevel != m_wasLevel;
    }
    m_wasLevel = isLevel;

    // Not compared with the turn before: the motors cut in the very turn of their release were cut
    // before it too. And asked again at each turn, until flight and the motors agree: a change
    // alone would miss a cut that follows, at the next turn, a release that flight had not told
    // yet.
    const bool areMotorsAsDecided = m_motor.isCut() != isArmed;
    if (!hasChanged && areMotorsAsDecided)
    {
        return;
    }
    if (!m_wakeUpWaits.exchange(true, std::memory_order_acq_rel))
    {
        post(FlightConditions{.time = data.time});
    }
}

void FlightInbox::clearWakeUp()
{
    m_wakeUpWaits.exchange(false, std::memory_order_acq_rel);
}

bool FlightInbox::takeAttitudeLoss()
{
    return m_wasAttitudeLost.exchange(false);
}

void FlightInbox::setArmed(bool isArmed)
{
    m_isArmed.store(isArmed);
}

bool FlightInbox::hasValue(const rc::RcSwitches &switches) const
{
    if (!m_lastSwitches.has_value())
    {
        return true;
    }
    if (m_isArmed.load())
    {
        // Else a throttle that shakes around its limit would post an event a frame, for nothing.
        return switches.armed != m_lastSwitches->armed;
    }
    return switches != *m_lastSwitches;
}

void FlightInbox::post(const FlightEvent &event)
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(event);
    ACT_OS_ASSERT(isAccepted && "flight is late by more events than its queue holds");
}

} // namespace quadrille::flight
