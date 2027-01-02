#include "flight/services/flight_inbox.hpp"

#include "attitude/models/attitude_data.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "flight/constants/arming_limits.hpp"
#include "flight/types/flight_event.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/types/rc_state.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>

#include <cstdint>

namespace quadrille::flight
{

FlightInbox::FlightInbox(const motor::MotorManager &motor,
                         act::ao::AbsActiveObject<FlightEvent> &events)
    : m_motor(motor),
      m_events(events)
{
}

void FlightInbox::open()
{
    m_isOpen.store(true);
}

void FlightInbox::onRcSwitches(const rc::RcSwitchesData &data)
{
    if (!m_isOpen.load())
    {
        return;
    }
    if (data.state != rc::RcState::RECEIVING)
    {
        // Forgotten: the first switches of the next link are posted, whatever they are.
        m_switches.reset();
        post(LinkDown{});
    }
    else if (data.switches.has_value() && data.switches != m_switches)
    {
        m_switches = data.switches;
        post(SwitchesChanged{*data.switches});
    }
}

void FlightInbox::onAttitude(const attitude::AttitudeData &data)
{
    if (!m_isOpen.load())
    {
        return;
    }
    // The tilt first: an attitude that is READY is taken with its own.
    if (data.orientation.has_value())
    {
        // Under the limit, and not "at or above" it refused: what is not a number is not under.
        const bool isLevel = attitude::tiltOf(*data.orientation) <
                             (m_isLevel ? ARMING_TILT_LIMIT : LEVEL_AGAIN_TILT);
        if (isLevel != m_isLevel)
        {
            m_isLevel = isLevel;
            post(LevelChanged{isLevel});
        }
    }
    if (data.state != m_attitude)
    {
        m_attitude = data.state;
        if (data.state == attitude::AttitudeState::READY)
        {
            post(AttitudeReady{});
        }
        else
        {
            post(AttitudeNotReady{data.state});
        }
    }
    const std::uint32_t motorCuts = m_motor.ownCuts();
    if (motorCuts != m_motorCuts)
    {
        m_motorCuts = motorCuts;
        post(MotorsCut{});
    }
}

void FlightInbox::onPublishDue()
{
    static_cast<void>(m_events.postEvent(PublishDue{}));
}

void FlightInbox::post(const FlightEvent &event)
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(event);
    ACT_OS_ASSERT(isAccepted && "flight is late by more events than its queue holds");
}

} // namespace quadrille::flight
