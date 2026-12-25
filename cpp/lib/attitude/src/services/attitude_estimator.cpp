#include "attitude/services/attitude_estimator.hpp"

#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/types/field_result.hpp"
#include "attitude/types/heading_state.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <cmath>
#include <string_view>

namespace quadrille::attitude
{

namespace
{

    /** @brief Whether a vector can be calculated with: its norm, which overflows first, is finite
     */
    bool isFinite(const imu::Vector3 &vector)
    {
        return std::isfinite(norm(vector));
    }

    /** @brief Why no field is accepted, as the end of a line of the logs */
    std::string_view reasonOf(FieldResult refusal)
    {
        switch (refusal)
        {
            case FieldResult::NORM_OUT_OF_RANGE:
                return "the norm of the last one is not that of the Earth";
            case FieldResult::TOO_VERTICAL:
                return "the last one is too vertical";
            case FieldResult::NONE:
            case FieldResult::OK:
                break;
        }
        return "none came";
    }

} // namespace

AttitudeEstimator::AttitudeEstimator(diag::DiagManager &diag,
                                     AbsAttitudeFilter &filter,
                                     AbsAttitudeListener &listener)
    : m_logger(diag.createLogger("attitude")),
      m_filter(filter),
      m_listener(listener)
{
}

bool AttitudeEstimator::init()
{
    return true;
}

void AttitudeEstimator::onImuData(const imu::ImuData &data, const motor::MotorThrusts &thrusts)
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
    if (!data.measures.angularRate.has_value() || !data.measures.acceleration.has_value() ||
        !areFinite(*data.measures.angularRate, *data.measures.acceleration))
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
    m_filter.step({.angularRate = *data.measures.angularRate,
                   .acceleration = *data.measures.acceleration,
                   .span = span.count(),
                   .thrusts = thrusts});
    tellOrientation(*data.measures.angularRate, data.time);
}

void AttitudeEstimator::onCompassData(const imu::CompassData &data)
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
    const FieldResult result = m_filter.takeField(*data.magneticField);
    if (result != FieldResult::OK)
    {
        m_refusal = result;
        return;
    }
    m_samplesWithoutField = 0;
    m_refusal = FieldResult::NONE;
    if (m_heading == HeadingState::DRIFTING)
    {
        m_heading = HeadingState::CORRECTED;
        m_logger.info() << "the heading is corrected by the compass";
    }
}

imu::Vector3 AttitudeEstimator::learntOffset() const
{
    return m_filter.learntOffset();
}

void AttitudeEstimator::takeImuState(imu::ImuState state, act::os::Clock::time_point time)
{
    switch (state)
    {
        case imu::ImuState::STARTING:
            tellState(AttitudeState::STARTING, time);
            break;
        case imu::ImuState::MEASURING:
            gatherAgain();
            m_isNotFiniteLogged = false;
            m_isNoGravityLogged = false;
            tellState(AttitudeState::STARTING, time);
            break;
        case imu::ImuState::LOST:
            tellState(AttitudeState::LOST, time);
            break;
    }
}

bool AttitudeEstimator::areFinite(const imu::Vector3 &angularRate, const imu::Vector3 &acceleration)
{
    if (isFinite(angularRate) && isFinite(acceleration))
    {
        return true;
    }
    if (!m_isNotFiniteLogged)
    {
        m_isNotFiniteLogged = true;
        m_logger.warning() << "a sample is not finite: taken as one without values";
    }
    return false;
}

void AttitudeEstimator::gatherAgain()
{
    m_gathered = 0;
    m_accelerations = {};
    m_field.reset();
}

void AttitudeEstimator::gather(const imu::Vector3 &angularRate,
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
        if (!m_isNoGravityLogged)
        {
            m_isNoGravityLogged = true;
            m_logger.warning() << "no gravity in the first samples: gathered again";
        }
        gatherAgain();
        return;
    }
    const FieldResult field = m_filter.start(mean, m_field);
    m_refusal = field == FieldResult::OK ? FieldResult::NONE : field;
    m_heading = m_filter.hasNorth() ? HeadingState::CORRECTED : HeadingState::DRIFTING;
    m_samplesWithoutField = 0;
    m_lastTime = time;
    m_state = AttitudeState::READY;
    if (m_filter.hasNorth())
    {
        m_logger.info() << "ready, the heading corrected by the compass";
    }
    else
    {
        m_logger.info() << "ready, the heading drifts: no field accepted, " << reasonOf(m_refusal);
    }
    tellOrientation(angularRate, time);
}

void AttitudeEstimator::countWithoutField()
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
                           << " samples, " << reasonOf(m_refusal);
    }
}

void AttitudeEstimator::tellState(AttitudeState state, act::os::Clock::time_point time)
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

void AttitudeEstimator::tellOrientation(const imu::Vector3 &angularRate,
                                        act::os::Clock::time_point time)
{
    m_listener.onAttitude({.state = AttitudeState::READY,
                           .time = time,
                           .orientation = m_filter.orientation(),
                           .angularRate = addScaled(angularRate, -1.0F, m_filter.learntOffset()),
                           .heading = m_heading});
}

} // namespace quadrille::attitude
