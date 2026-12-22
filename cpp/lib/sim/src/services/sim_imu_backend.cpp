#include "sim/services/sim_imu_backend.hpp"

#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/types/step_result.hpp"

#include <optional>

namespace quadrille::sim
{

void SimImuBackend::giveSample(const imu::ImuMeasures &measures)
{
    if (m_listener == nullptr)
    {
        return;
    }
    m_given = measures;
    m_listener->onDataReady();
}

void SimImuBackend::giveField(const imu::Vector3 &field)
{
    m_givenField = field;
}

SimImuBackend::StartResult SimImuBackend::start(imu::AbsImuBackendListener &listener)
{
    m_listener = &listener;
    return StartResult::OK;
}

imu::StepResult SimImuBackend::probe()
{
    return endStep();
}

imu::StepResult SimImuBackend::configure()
{
    m_field.reset();
    return endStep();
}

imu::StepResult SimImuBackend::read()
{
    m_measures = m_given;
    m_isCompassTurn = m_givenField.has_value();
    if (m_isCompassTurn)
    {
        m_field = m_givenField;
        m_givenField.reset();
    }
    return endStep();
}

void SimImuBackend::abort()
{
}

imu::ImuMeasures SimImuBackend::measures() const
{
    return m_measures;
}

bool SimImuBackend::isCompassTurn() const
{
    return m_isCompassTurn;
}

std::optional<imu::Vector3> SimImuBackend::magneticField() const
{
    return m_field;
}

imu::StepResult SimImuBackend::compassResult() const
{
    return imu::StepResult::OK;
}

imu::StepResult SimImuBackend::endStep()
{
    m_listener->onStepDone(imu::StepResult::OK);
    return imu::StepResult::OK;
}

} // namespace quadrille::sim
