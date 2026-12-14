#include "baro/services/baro_state_machine.hpp"

#include "baro/constants/baro_timings.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::baro
{

BaroStateMachine::Actions BaroStateMachine::start()
{
    Actions actions;
    m_state = State::PROBING;
    m_step = BaroStep::PROBE;
    m_failedReads = 0;
    m_publicState = BaroState::STARTING;
    actions.startStep = BaroStep::PROBE;
    actions.newState = BaroState::STARTING;
    return actions;
}

BaroStateMachine::Actions BaroStateMachine::onStepDone(StepResult result)
{
    Actions actions;
    if (!m_step)
    {
        return actions;
    }
    const BaroStep step = *m_step;
    m_step.reset();
    if (result != StepResult::OK)
    {
        failStep(step, actions);
        return actions;
    }
    switch (step)
    {
        case BaroStep::PROBE:
            m_state = State::CONFIGURING;
            m_step = BaroStep::CONFIGURE;
            actions.startStep = BaroStep::CONFIGURE;
            break;
        case BaroStep::CONFIGURE:
            // MEASURING is told at the first read that ends OK: until then, no sample comes.
            m_state = State::MEASURING;
            m_failedReads = 0;
            break;
        case BaroStep::READ:
            m_failedReads = 0;
            if (m_publicState != BaroState::MEASURING)
            {
                m_publicState = BaroState::MEASURING;
                actions.newState = BaroState::MEASURING;
            }
            actions.sample = Sample::WITH_VALUES;
            break;
    }
    return actions;
}

BaroStateMachine::Actions BaroStateMachine::onStepDeadline()
{
    Actions actions;
    if (!m_step)
    {
        return actions;
    }
    const BaroStep step = *m_step;
    m_step.reset();
    actions.abortStep = true;
    failStep(step, actions);
    return actions;
}

BaroStateMachine::Actions BaroStateMachine::onReadDue()
{
    Actions actions;
    if (m_state != State::MEASURING)
    {
        return actions;
    }
    if (m_step)
    {
        ++m_missedSamples;
    }
    else
    {
        m_step = BaroStep::READ;
        actions.startStep = BaroStep::READ;
    }
    return actions;
}

BaroStateMachine::Actions BaroStateMachine::onRetryDue()
{
    Actions actions;
    if (m_state != State::LOST)
    {
        return actions;
    }
    m_state = State::PROBING;
    m_step = BaroStep::PROBE;
    actions.startStep = BaroStep::PROBE;
    return actions;
}

BaroStateMachine::State BaroStateMachine::state() const
{
    return m_state;
}

BaroState BaroStateMachine::publicState() const
{
    return m_publicState;
}

std::optional<BaroStep> BaroStateMachine::stepRunning() const
{
    return m_step;
}

std::uint32_t BaroStateMachine::missedSamples() const
{
    return m_missedSamples;
}

void BaroStateMachine::lose(Actions &actions)
{
    m_state = State::LOST;
    actions.startRetry = true;
    if (m_publicState != BaroState::LOST)
    {
        m_publicState = BaroState::LOST;
        actions.newState = BaroState::LOST;
    }
}

void BaroStateMachine::failRead(Actions &actions)
{
    ++m_failedReads;
    if (m_failedReads >= READ_FAILURES)
    {
        m_failedReads = 0;
        lose(actions);
    }
    else if (m_publicState == BaroState::MEASURING)
    {
        // Before the first read that ends OK, the failed reads are not told.
        actions.sample = Sample::WITHOUT_VALUES;
    }
}

void BaroStateMachine::failStep(BaroStep step, Actions &actions)
{
    if (step == BaroStep::READ)
    {
        failRead(actions);
    }
    else
    {
        lose(actions);
    }
}

} // namespace quadrille::baro
