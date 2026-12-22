#include "sim/services/sim_baro_backend.hpp"

#include "baro/models/baro_measures.hpp"
#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/types/step_result.hpp"

namespace quadrille::sim
{

void SimBaroBackend::givePressure(float pressure)
{
    m_given = pressure;
}

void SimBaroBackend::start(baro::AbsBaroBackendListener &listener)
{
    m_listener = &listener;
}

baro::StepResult SimBaroBackend::probe()
{
    return endStep();
}

baro::StepResult SimBaroBackend::configure()
{
    return endStep();
}

baro::StepResult SimBaroBackend::read()
{
    if (!m_given.has_value())
    {
        return baro::StepResult::NO_DATA;
    }
    m_pressure = m_given;
    return endStep();
}

void SimBaroBackend::abort()
{
}

baro::BaroMeasures SimBaroBackend::measures() const
{
    return {.pressure = m_pressure, .temperature = {}};
}

baro::StepResult SimBaroBackend::endStep()
{
    m_listener->onStepDone(baro::StepResult::OK);
    return baro::StepResult::OK;
}

} // namespace quadrille::sim
