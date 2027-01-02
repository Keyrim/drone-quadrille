#include "flight_components.hpp"

#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude_relay.hpp"
#include "baro/services/baro_manager.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/esc_manager.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_manager.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/services/imu_manager.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/rc_manager.hpp"
#include "sim/services/sim_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille
{

FlightComponents::FlightComponents(time::Clocks clocks,
                                   diag::DiagManager &diag,
                                   sim::SimManager &sim,
                                   esc::AbsEscBackend &motors,
                                   rc::AbsRcBackend &radio,
                                   attitude::AbsAttitudeFilter &filter,
                                   attitude::AbsAttitudeListener &listener,
                                   attitude::AbsAttitudeFilter *observed)
    : m_clocks(clocks),
      m_diag(diag),
      m_sim(sim),
      m_motors(motors),
      m_radio(radio),
      m_filter(filter),
      m_attitudeListener(listener),
      m_observed(observed),
      m_stickRelay(sim)
{
}

FlightComponents::StartResult FlightComponents::start(telemetry::TelemetryNode &parent)
{
    const diag::Logger &logger = m_diag.rootLogger();

    esc::EscManager &esc = m_esc.emplace(m_diag, m_motors);
    if (!esc.init())
    {
        logger.error()
            << "esc did not start: no esc, no motor, no attitude, no sensor, no flight, no rc";
        return StartResult::NO_ESC;
    }
    // The settings by default are those of the drone of Gazebo: its rotors are in the order of
    // the places, and a command is a speed.
    motor::MotorManager &motor = m_motor.emplace(m_diag, esc, motor::MotorConfig{});
    if (!motor.init())
    {
        logger.error() << "motor did not start: no motor, no attitude, no sensor, no flight, no rc";
        return StartResult::NO_MOTOR;
    }

    // The inbox of flight before attitude, whose listener it is, by the relay. flight itself is
    // made after: it needs attitude.
    flight::FlightInbox &inbox = m_flightInbox.emplace(motor, m_flightEvents);
    AttitudeRelay &relay = m_attitudeRelay.emplace(inbox, m_attitudeListener);

    // attitude before imu, whose listener it is.
    attitude::AttitudeManager &attitude = m_attitude.emplace(m_clocks,
                                                             m_diag,
                                                             parent,
                                                             motor,
                                                             m_filter,
                                                             m_attitudeEvents,
                                                             relay,
                                                             m_observed);
    if (!attitude.init())
    {
        logger.error() << "attitude did not start: no attitude, no sensor, no flight, no rc";
        return StartResult::NO_ATTITUDE;
    }
    m_attitudeEvents.start(attitude);

    // Neutral: Gazebo gives the measures in the axes of the drone, and their bias is what a
    // calibration leaves.
    imu::ImuManager &imu = m_imu.emplace(m_clocks,
                                         m_diag,
                                         parent,
                                         m_imuEvents,
                                         m_sim.imuBackend(),
                                         attitude,
                                         imu::ImuConfig{});
    if (!imu.init())
    {
        logger.error() << "imu did not start: no imu, no baro, no flight, no rc";
        return StartResult::NO_IMU;
    }
    m_imuEvents.start(imu);

    baro::BaroManager &baro =
        m_baro.emplace(m_clocks, m_diag, parent, m_baroEvents, m_sim.baroBackend(), m_baroListener);
    if (!baro.init())
    {
        logger.error() << "baro did not start: no baro, no flight, no rc";
        return StartResult::NO_BARO;
    }
    m_baroEvents.start(baro);

    // flight before rc, whose listener it is.
    flight::FlightManager &flight =
        m_flight.emplace(m_clocks, m_diag, parent, attitude, motor, inbox, m_flightListener);
    if (!flight.init())
    {
        logger.error() << "flight did not start: no flight, no rc";
        return StartResult::NO_FLIGHT;
    }
    m_flightEvents.start(flight);

    // The last one: its init() starts the backend of the radio, which calls rc from then on, from
    // another thread.
    m_rcListeners = {&flight, &m_stickRelay};
    rc::RcManager &rc = m_rc.emplace(m_clocks, m_diag, parent, m_rcEvents, m_radio, m_rcListeners);
    if (!rc.init())
    {
        logger.error() << "rc did not start";
        return StartResult::NO_RC;
    }
    m_rcEvents.start(rc);
    return StartResult::OK;
}

void FlightComponents::startSteps()
{
    // flight after rc, which posts to it.
    m_sim.startSteps({m_rcEvents, m_flightEvents, m_imuEvents, m_baroEvents, m_attitudeEvents});
}

std::uint32_t FlightComponents::overwrittenSamples() const
{
    return m_attitude.has_value() ? m_attitude->overwrittenSamples() : 0;
}

} // namespace quadrille
