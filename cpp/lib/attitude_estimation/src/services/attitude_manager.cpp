#include "attitude_estimation/services/attitude_manager.hpp"

#include "attitude_estimation/services/abs_attitude_listener.hpp"
#include "attitude_estimation/services/attitude_filter.hpp"
#include "attitude_estimation/types/attitude_state.hpp"
#include "attitude_estimation/types/heading_state.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/utilities/vector3_math.hpp"

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::attitude_estimation
{

AttitudeManager::AttitudeManager(diag::DiagManager &diag, AbsAttitudeListener &listener)
    : m_logger(diag.createLogger("attitude")),
      m_listener(listener)
{
}

bool AttitudeManager::init()
{
    return true;
}

void AttitudeManager::onImuData(const imu::ImuData &data)
{
    if (m_imuState != data.state)
    {
        m_imuState = data.state;
        takeImuState(data.state, data.time);
    }
    if (data.state != imu::ImuState::MEASURING)
    {
        return;
    }
    const bool isReady = m_state == AttitudeState::READY;
    if (isReady)
    {
        countWithoutField();
    }
    if (!data.measures.angularRate.has_value() || !data.measures.acceleration.has_value())
    {
        return;
    }
    if (!isReady)
    {
        gather(*data.measures.angularRate, *data.measures.acceleration, data.time);
        return;
    }
    // A measure, not a timeout: the span that the rate turned the drone for.
    const std::chrono::duration<float> span = data.time - m_lastTime;
    m_lastTime = data.time;
    m_filter.step(*data.measures.angularRate, *data.measures.acceleration, span.count());
    tellOrientation(*data.measures.angularRate, data.time);
}

void AttitudeManager::onCompassData(const imu::CompassData &data)
{
    if (!data.magneticField.has_value())
    {
        return;
    }
    if (m_state != AttitudeState::READY)
    {
        m_field = data.magneticField;
        return;
    }
    if (m_filter.takeField(*data.magneticField) != AttitudeFilter::FieldResult::OK)
    {
        return;
    }
    m_samplesWithoutField = 0;
    if (m_heading == HeadingState::DRIFTING)
    {
        m_heading = HeadingState::CORRECTED;
        m_logger.info() << "the heading is corrected by the compass";
    }
}

imu::Vector3 AttitudeManager::learntOffset() const
{
    return m_filter.learntOffset();
}

void AttitudeManager::takeImuState(imu::ImuState state, act::os::Clock::time_point time)
{
    switch (state)
    {
        case imu::ImuState::STARTING:
            tellState(AttitudeState::STARTING, time);
            break;
        case imu::ImuState::MEASURING:
            gatherAgain();
            tellState(AttitudeState::STARTING, time);
            break;
        case imu::ImuState::LOST:
            tellState(AttitudeState::LOST, time);
            break;
    }
}

void AttitudeManager::gatherAgain()
{
    m_gathered = 0;
    m_accelerations = {};
    m_field.reset();
}

void AttitudeManager::gather(const imu::Vector3 &angularRate,
                             const imu::Vector3 &acceleration,
                             act::os::Clock::time_point time)
{
    m_accelerations = addScaled(m_accelerations, 1.0F, acceleration);
    ++m_gathered;
    if (m_gathered < START_SAMPLES)
    {
        return;
    }
    const imu::Vector3 mean =
        addScaled({}, 1.0F / static_cast<float>(START_SAMPLES), m_accelerations);
    if (norm(mean) < LEAST_START_ACCELERATION)
    {
        gatherAgain();
        return;
    }
    m_filter.start(mean, m_field);
    m_heading = m_filter.hasNorth() ? HeadingState::CORRECTED : HeadingState::DRIFTING;
    m_samplesWithoutField = 0;
    m_lastTime = time;
    m_state = AttitudeState::READY;
    m_logger.info() << (m_filter.hasNorth() ? "ready, the heading corrected by the compass"
                                            : "ready, the heading drifts: no field accepted yet");
    tellOrientation(angularRate, time);
}

void AttitudeManager::countWithoutField()
{
    if (m_samplesWithoutField == DRIFTING_SAMPLES)
    {
        return;
    }
    ++m_samplesWithoutField;
    if (m_samplesWithoutField == DRIFTING_SAMPLES && m_heading == HeadingState::CORRECTED)
    {
        m_heading = HeadingState::DRIFTING;
        m_logger.warning() << "the heading drifts: no field accepted for " << DRIFTING_SAMPLES
                           << " samples";
    }
}

void AttitudeManager::tellState(AttitudeState state, act::os::Clock::time_point time)
{
    if (m_state == state)
    {
        return;
    }
    m_state = state;
    m_heading = HeadingState::DRIFTING;
    if (state == AttitudeState::LOST)
    {
        m_logger.warning() << "lost, with the IMU";
    }
    else
    {
        m_logger.info() << attitudeStateName(state);
    }
    m_listener.onAttitude(
        {.state = state, .time = time, .orientation = {}, .angularRate = {}, .heading = m_heading});
}

void AttitudeManager::tellOrientation(const imu::Vector3 &angularRate,
                                      act::os::Clock::time_point time)
{
    m_listener.onAttitude({.state = AttitudeState::READY,
                           .time = time,
                           .orientation = m_filter.orientation(),
                           .angularRate = addScaled(angularRate, -1.0F, m_filter.learntOffset()),
                           .heading = m_heading});
}

} // namespace quadrille::attitude_estimation
