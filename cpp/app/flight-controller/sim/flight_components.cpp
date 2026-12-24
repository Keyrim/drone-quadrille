#include "flight_components.hpp"

#include "attitude/services/attitude_manager.hpp"
#include "baro/services/baro_manager.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/services/imu_manager.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "sim/services/sim_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

namespace quadrille
{

FlightComponents::FlightComponents(time::Clocks clocks,
                                   diag::DiagManager &diag,
                                   sim::SimManager &sim)
    : m_clocks(clocks),
      m_diag(diag),
      m_sim(sim)
{
}

FlightComponents::StartResult FlightComponents::start(telemetry::TelemetryNode &parent)
{
    const diag::Logger &logger = m_diag.rootLogger();

    esc::EscManager &esc = m_esc.emplace(m_diag, m_sim.escBackend());
    if (!esc.init())
    {
        logger.error() << "esc did not start: no esc, no motor, no attitude, no sensor";
        return StartResult::NO_ESC;
    }
    // The settings by default are those of the drone of Gazebo: its rotors are in the order of
    // the places, and a command is a speed.
    motor::MotorManager &motor = m_motor.emplace(m_diag, esc, motor::MotorConfig{});
    if (!motor.init())
    {
        logger.error() << "motor did not start: no motor, no attitude, no sensor";
        return StartResult::NO_MOTOR;
    }

    // attitude before imu, whose listener it is.
    attitude::AttitudeManager &attitude =
        m_attitude.emplace(m_clocks, m_diag, parent, motor, m_attitudeEvents, m_attitudeListener);
    if (!attitude.init())
    {
        logger.error() << "attitude did not start: no attitude, no sensor";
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
        logger.error() << "imu did not start: no imu, no baro";
        return StartResult::NO_IMU;
    }
    m_imuEvents.start(imu);

    baro::BaroManager &baro =
        m_baro.emplace(m_clocks, m_diag, parent, m_baroEvents, m_sim.baroBackend(), m_baroListener);
    if (!baro.init())
    {
        logger.error() << "baro did not start";
        return StartResult::NO_BARO;
    }
    m_baroEvents.start(baro);
    return StartResult::OK;
}

void FlightComponents::startSteps()
{
    m_sim.startSteps({m_imuEvents, m_baroEvents, m_attitudeEvents});
}

} // namespace quadrille
