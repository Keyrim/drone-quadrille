#include "baro/services/baro_manager.hpp"

#include "baro/constants/baro_timings.hpp"
#include "baro/models/baro_data.hpp"
#include "baro/services/abs_baro_backend.hpp"
#include "baro/services/abs_baro_driver.hpp"
#include "baro/services/abs_baro_listener.hpp"
#include "baro/services/baro_state_machine.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"

#include <atomic>
#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::baro
{

namespace
{

    /** @brief How a step that passed its deadline failed, in the logs */
    constexpr std::string_view DEADLINE_PASSED = "deadline passed";

    /**
     * @brief Take the event of a countdown
     * @note A countdown stopped or started again may still make the call it had begun
     *       (docs/architecture/components/time.md#risks): an event posted while the countdown
     *       runs again is from a start before, and is ignored.
     * @param due The event, cleared
     * @param countdown Its countdown
     * @return Whether the event was posted, and by the countdown that ran last
     */
    bool takeCountdown(std::atomic<bool> &due, const time::Timeout &countdown)
    {
        return due.exchange(false, std::memory_order_acquire) && !countdown.isRunning();
    }

} // namespace

BaroManager::BaroManager(time::TimeManager &time,
                         diag::DiagManager &diag,
                         AbsBaroDriver &driver,
                         AbsBaroBackend &backend,
                         AbsBaroListener &listener)
    : m_time(time),
      m_logger(diag.createLogger("baro")),
      m_driver(driver),
      m_backend(backend),
      m_listener(listener),
      m_stepDeadline(time.createTimeout<time::SystemClock, &BaroManager::postStepDeadline>(*this)),
      m_readTimer(time.createTimer<time::LogicalClock, &BaroManager::postReadDue>(*this)),
      m_retry(time.createTimeout<time::SystemClock, &BaroManager::postRetry>(*this))
{
}

bool BaroManager::init()
{
    if (m_driver.start(*this) != AbsBaroDriver::StartResult::OK)
    {
        m_logger.error() << "not started: no task";
        return false;
    }
    m_backend.start(*this);
    m_readTimer.start(READ_PERIOD);
    m_startDue.store(true, std::memory_order_release);
    m_driver.wakeUp();
    return true;
}

std::uint32_t BaroManager::missedSamples() const
{
    return m_machine.missedSamples();
}

void BaroManager::onStepDone(StepResult result)
{
    m_stepDone.store(static_cast<std::uint8_t>(result), std::memory_order_release);
    m_driver.wakeUpFromInterrupt();
}

void BaroManager::onWakeUp()
{
    takeStart();
    takeStepDone();
    takeStepDeadline();
    takeReadDue();
    takeRetry();
}

void BaroManager::postStepDeadline()
{
    m_stepDeadlineDue.store(true, std::memory_order_release);
    m_driver.wakeUp();
}

void BaroManager::postReadDue()
{
    m_readDue.store(true, std::memory_order_release);
    m_driver.wakeUp();
}

void BaroManager::postRetry()
{
    m_retryDue.store(true, std::memory_order_release);
    m_driver.wakeUp();
}

void BaroManager::takeStart()
{
    if (m_startDue.exchange(false, std::memory_order_acquire))
    {
        apply(m_machine.start());
    }
}

void BaroManager::takeStepDone()
{
    const std::uint8_t done = m_stepDone.exchange(NO_STEP_DONE, std::memory_order_acquire);
    if (done == NO_STEP_DONE)
    {
        return;
    }
    m_stepDeadline.stop();
    apply(endStep(static_cast<StepResult>(done)));
}

void BaroManager::takeStepDeadline()
{
    if (!takeCountdown(m_stepDeadlineDue, m_stepDeadline))
    {
        return;
    }
    const std::optional<BaroStep> step = m_machine.stepRunning();
    const Actions actions = m_machine.onStepDeadline();
    if (step.has_value())
    {
        logFailure(*step, DEADLINE_PASSED, actions);
    }
    apply(actions);
}

void BaroManager::takeReadDue()
{
    if (!m_readDue.exchange(false, std::memory_order_acquire))
    {
        return;
    }
    // The time of the sample: the logical time when the task takes the read due.
    const time::TimePoint<time::LogicalClock> time = m_time.now<time::LogicalClock>();
    const Actions actions = m_machine.onReadDue();
    if (actions.startStep == BaroStep::READ)
    {
        m_sampleTime = time;
    }
    apply(actions);
}

void BaroManager::takeRetry()
{
    if (takeCountdown(m_retryDue, m_retry))
    {
        apply(m_machine.onRetryDue());
    }
}

BaroManager::Actions BaroManager::endStep(StepResult result)
{
    const std::optional<BaroStep> step = m_machine.stepRunning();
    const Actions actions = m_machine.onStepDone(result);
    if (step.has_value() && result != StepResult::OK)
    {
        logFailure(*step, stepResultName(result), actions);
    }
    return actions;
}

void BaroManager::apply(Actions actions)
{
    // A loop, not a call of itself: a step that ends at once is fed back to the machine, whose
    // actions are applied in turn.
    for (;;)
    {
        if (actions.abortStep)
        {
            abortStep();
        }
        if (actions.startRetry)
        {
            m_retry.start(RETRY_DELAY);
        }
        tell(actions);
        if (!actions.startStep.has_value())
        {
            return;
        }
        const BaroStep step = *actions.startStep;
        const StepResult result = callStep(step);
        if (result == StepResult::OK && step != BaroStep::CONFIGURE)
        {
            m_stepDeadline.start(STEP_DEADLINE);
            return;
        }
        // A configuration is done at once, whatever its result, and a step that failed at once
        // never ends later: either way its end is fed back now.
        actions = endStep(result);
    }
}

void BaroManager::abortStep()
{
    m_backend.abort();
    m_stepDeadline.stop();
    // An end told before or during abort() is the one of the step aborted: never taken as the end
    // of the next step.
    m_stepDone.store(NO_STEP_DONE, std::memory_order_relaxed);
}

StepResult BaroManager::callStep(BaroStep step)
{
    switch (step)
    {
        case BaroStep::PROBE:
            return m_backend.probe();
        case BaroStep::CONFIGURE:
            return m_backend.configure();
        case BaroStep::READ:
            break;
    }
    return m_backend.read();
}

void BaroManager::tell(const Actions &actions)
{
    if (actions.newState.has_value())
    {
        const BaroState state = *actions.newState;
        if (state == BaroState::LOST)
        {
            // TBD: raise the system error of the barometer; blocked by the system errors of diag.
            m_failedRetries = 0;
        }
        else if (state == BaroState::MEASURING)
        {
            m_readFailureLogged = false;
            if (m_state == BaroState::LOST)
            {
                // TBD: clear the system error of the barometer; blocked by the system errors of
                // diag.
                m_logger.info() << "back: measuring again after " << m_failedRetries
                                << " failed retries";
            }
        }
        m_state = state;
        m_listener.onBaroData(
            {.state = state, .time = m_time.now<time::LogicalClock>(), .measures = {}});
    }
    if (actions.sample != BaroStateMachine::Sample::NONE)
    {
        BaroData data{.state = m_machine.publicState(), .time = m_sampleTime, .measures = {}};
        if (actions.sample == BaroStateMachine::Sample::WITH_VALUES)
        {
            data.measures = m_backend.measures();
        }
        m_listener.onBaroData(data);
    }
}

void BaroManager::logFailure(BaroStep step, std::string_view why, const Actions &actions)
{
    if (actions.newState == BaroState::LOST)
    {
        if (step == BaroStep::READ)
        {
            m_logger.warning() << "lost: " << READ_FAILURES
                               << " reads failed in a row, the last: " << why;
        }
        else
        {
            m_logger.warning() << "lost: " << baroStepName(step) << " failed: " << why;
        }
    }
    else if (actions.startRetry)
    {
        ++m_failedRetries;
        m_logger.debug() << "retry " << m_failedRetries << ": " << baroStepName(step)
                         << " failed: " << why;
    }
    else if (!m_readFailureLogged)
    {
        // At the rate of the samples, a flaky bus would flood the link of the logs: only the first
        // failed read since MEASURING is logged; each one still reaches the listener.
        m_readFailureLogged = true;
        m_logger.warning() << baroStepName(step) << " failed: " << why
                           << "; the next ones are not logged";
    }
}

} // namespace quadrille::baro
