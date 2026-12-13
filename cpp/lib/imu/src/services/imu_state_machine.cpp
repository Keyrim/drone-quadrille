#include "imu/services/imu_state_machine.hpp"

#include "imu/constants/imu_timings.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::imu
{

ImuStateMachine::Actions ImuStateMachine::start()
{
    Actions actions;
    m_state = State::PROBING;
    m_step = ImuStep::PROBE;
    m_failedReads = 0;
    m_publicState = ImuState::STARTING;
    actions.startStep = ImuStep::PROBE;
    actions.newState = ImuState::STARTING;
    return actions;
}

ImuStateMachine::Actions ImuStateMachine::onStepDone(StepResult result)
{
    Actions actions;
    if (!m_step)
    {
        return actions;
    }
    const ImuStep step = *m_step;
    m_step.reset();
    if (result != StepResult::OK)
    {
        failStep(step, actions);
        return actions;
    }
    switch (step)
    {
        case ImuStep::PROBE:
            m_state = State::CONFIGURING;
            m_step = ImuStep::CONFIGURE;
            actions.startStep = ImuStep::CONFIGURE;
            break;
        case ImuStep::CONFIGURE:
            // MEASURING is told at the first data ready: until then, no sample comes.
            m_state = State::MEASURING;
            m_failedReads = 0;
            actions.watchdog = TimerOrder::START;
            break;
        case ImuStep::READ:
            m_failedReads = 0;
            actions.sample = Sample::WITH_VALUES;
            break;
    }
    return actions;
}

ImuStateMachine::Actions ImuStateMachine::onStepDeadline()
{
    Actions actions;
    if (!m_step)
    {
        return actions;
    }
    const ImuStep step = *m_step;
    m_step.reset();
    actions.abortStep = true;
    failStep(step, actions);
    return actions;
}

ImuStateMachine::Actions ImuStateMachine::onDataReady()
{
    Actions actions;
    if (m_state != State::MEASURING)
    {
        return actions;
    }
    actions.watchdog = TimerOrder::START;
    if (m_publicState != ImuState::MEASURING)
    {
        m_publicState = ImuState::MEASURING;
        actions.newState = ImuState::MEASURING;
    }
    if (m_step)
    {
        ++m_missedSamples;
    }
    else
    {
        m_step = ImuStep::READ;
        actions.startStep = ImuStep::READ;
    }
    return actions;
}

ImuStateMachine::Actions ImuStateMachine::onWatchdog()
{
    Actions actions;
    if (m_state != State::MEASURING)
    {
        return actions;
    }
    if (m_step)
    {
        actions.abortStep = true;
        m_step.reset();
    }
    lose(actions);
    return actions;
}

ImuStateMachine::Actions ImuStateMachine::onRetryDue()
{
    Actions actions;
    if (m_state != State::LOST)
    {
        return actions;
    }
    m_state = State::PROBING;
    m_step = ImuStep::PROBE;
    actions.startStep = ImuStep::PROBE;
    return actions;
}

ImuStateMachine::State ImuStateMachine::state() const
{
    return m_state;
}

ImuState ImuStateMachine::publicState() const
{
    return m_publicState;
}

std::optional<ImuStep> ImuStateMachine::stepRunning() const
{
    return m_step;
}

std::uint32_t ImuStateMachine::missedSamples() const
{
    return m_missedSamples;
}

void ImuStateMachine::lose(Actions &actions)
{
    m_state = State::LOST;
    actions.watchdog = TimerOrder::STOP;
    actions.startRetry = true;
    if (m_publicState != ImuState::LOST)
    {
        m_publicState = ImuState::LOST;
        actions.newState = ImuState::LOST;
    }
}

void ImuStateMachine::failRead(Actions &actions)
{
    ++m_failedReads;
    if (m_failedReads >= READ_FAILURES)
    {
        m_failedReads = 0;
        lose(actions);
    }
    else
    {
        actions.sample = Sample::WITHOUT_VALUES;
    }
}

void ImuStateMachine::failStep(ImuStep step, Actions &actions)
{
    if (step == ImuStep::READ)
    {
        failRead(actions);
    }
    else
    {
        lose(actions);
    }
}

} // namespace quadrille::imu
