#include "imu/services/imu_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "imu/constants/imu_timings.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/imu_state_machine.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"
#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"
#include "worker/services/abs_worker.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::imu
{

namespace
{

    /** @brief The bits of a word of the time of a data ready */
    constexpr unsigned WORD_BITS = 32;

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

    /** @brief Get a duration in whole milliseconds, for the logs */
    std::int64_t toMilliseconds(time::Duration duration)
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    }

} // namespace

ImuManager::ImuManager(time::TimeManager &time,
                       diag::DiagManager &diag,
                       worker::AbsWorker &worker,
                       AbsImuBackend &backend,
                       AbsImuListener &listener)
    : m_time(time),
      m_logger(diag.createLogger("imu")),
      m_worker(worker),
      m_backend(backend),
      m_listener(listener),
      m_stepDeadline(time.createTimeout<time::SystemClock, &ImuManager::postStepDeadline>(*this)),
      m_watchdog(time.createTimeout<time::LogicalClock, &ImuManager::postWatchdog>(*this)),
      m_retry(time.createTimeout<time::SystemClock, &ImuManager::postRetry>(*this))
{
}

bool ImuManager::init()
{
    if (m_worker.start(*this) != worker::AbsWorker::StartResult::OK)
    {
        m_logger.error() << "not started: no task";
        return false;
    }
    if (m_backend.start(*this) != AbsImuBackend::StartResult::OK)
    {
        m_logger.error() << "not started: no data ready";
        return false;
    }
    m_startDue.store(true, std::memory_order_release);
    m_worker.wakeUp();
    return true;
}

std::uint32_t ImuManager::missedSamples() const
{
    return m_machine.missedSamples();
}

void ImuManager::onDataReady()
{
    storeDataReadyTime(m_time.now<time::LogicalClock>());
    m_dataReady.store(true, std::memory_order_release);
    m_worker.wakeUpFromInterrupt();
}

void ImuManager::onStepDone(StepResult result)
{
    m_stepDone.store(static_cast<std::uint8_t>(result), std::memory_order_release);
    m_worker.wakeUpFromInterrupt();
}

void ImuManager::onWakeUp()
{
    takeStart();
    takeStepDone();
    takeStepDeadline();
    takeDataReady();
    takeWatchdog();
    takeRetry();
}

void ImuManager::postStepDeadline()
{
    m_stepDeadlineDue.store(true, std::memory_order_release);
    m_worker.wakeUp();
}

void ImuManager::postWatchdog()
{
    m_watchdogDue.store(true, std::memory_order_release);
    m_worker.wakeUp();
}

void ImuManager::postRetry()
{
    m_retryDue.store(true, std::memory_order_release);
    m_worker.wakeUp();
}

void ImuManager::takeStart()
{
    if (m_startDue.exchange(false, std::memory_order_acquire))
    {
        apply(m_machine.start());
    }
}

void ImuManager::takeStepDone()
{
    const std::uint8_t done = m_stepDone.exchange(NO_STEP_DONE, std::memory_order_acquire);
    if (done == NO_STEP_DONE)
    {
        return;
    }
    m_stepDeadline.stop();
    apply(endStep(static_cast<StepResult>(done)));
}

void ImuManager::takeStepDeadline()
{
    if (!takeCountdown(m_stepDeadlineDue, m_stepDeadline))
    {
        return;
    }
    const std::optional<ImuStep> step = m_machine.stepRunning();
    const Actions actions = m_machine.onStepDeadline();
    if (step.has_value())
    {
        logFailure(*step, DEADLINE_PASSED, actions);
    }
    apply(actions);
}

void ImuManager::takeDataReady()
{
    if (!m_dataReady.exchange(false, std::memory_order_acquire))
    {
        return;
    }
    const time::TimePoint<time::LogicalClock> time = loadDataReadyTime();
    const Actions actions = m_machine.onDataReady();
    if (actions.startStep == ImuStep::READ)
    {
        m_sampleTime = time;
    }
    apply(actions);
}

void ImuManager::takeWatchdog()
{
    if (!takeCountdown(m_watchdogDue, m_watchdog))
    {
        return;
    }
    const Actions actions = m_machine.onWatchdog();
    if (actions.newState == ImuState::LOST)
    {
        m_logger.warning() << "lost: no data ready for " << toMilliseconds(WATCHDOG) << " ms";
    }
    else if (actions.startRetry)
    {
        // Configured on a retry, but no data ready came: a failed retry of the run.
        ++m_failedRetries;
        m_logger.debug() << "retry " << m_failedRetries << ": no data ready for "
                         << toMilliseconds(WATCHDOG) << " ms";
    }
    apply(actions);
}

void ImuManager::takeRetry()
{
    if (takeCountdown(m_retryDue, m_retry))
    {
        apply(m_machine.onRetryDue());
    }
}

ImuManager::Actions ImuManager::endStep(StepResult result)
{
    const std::optional<ImuStep> step = m_machine.stepRunning();
    const Actions actions = m_machine.onStepDone(result);
    if (!step.has_value())
    {
        return actions;
    }
    if (result != StepResult::OK)
    {
        logFailure(*step, stepResultName(result), actions);
    }
    else if (*step != ImuStep::PROBE)
    {
        logCompass(*step);
    }
    return actions;
}

void ImuManager::apply(Actions actions)
{
    // A loop, not a call of itself: a step that fails at once is fed back to the machine, whose
    // actions are applied in turn; a failed step never starts another, so it ends there.
    for (;;)
    {
        if (actions.abortStep)
        {
            abortStep();
        }
        switch (actions.watchdog)
        {
            case ImuStateMachine::TimerOrder::KEEP:
                break;
            case ImuStateMachine::TimerOrder::START:
                m_watchdog.start(WATCHDOG);
                break;
            case ImuStateMachine::TimerOrder::STOP:
                m_watchdog.stop();
                break;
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
        const StepResult result = callStep(*actions.startStep);
        if (result == StepResult::OK)
        {
            m_stepDeadline.start(STEP_DEADLINE);
            return;
        }
        actions = endStep(result);
    }
}

void ImuManager::abortStep()
{
    m_backend.abort();
    m_stepDeadline.stop();
    // An end told before or during abort() is the one of the step aborted: never taken as the end
    // of the next step.
    m_stepDone.store(NO_STEP_DONE, std::memory_order_relaxed);
}

StepResult ImuManager::callStep(ImuStep step)
{
    switch (step)
    {
        case ImuStep::PROBE:
            return m_backend.probe();
        case ImuStep::CONFIGURE:
            return m_backend.configure();
        case ImuStep::READ:
            break;
    }
    return m_backend.read();
}

void ImuManager::tell(const Actions &actions)
{
    if (actions.sample != ImuStateMachine::Sample::NONE)
    {
        ImuData data{.state = m_machine.publicState(), .time = m_sampleTime, .measures = {}};
        if (actions.sample == ImuStateMachine::Sample::WITH_VALUES)
        {
            data.measures = m_backend.measures();
        }
        m_listener.onImuData(data);
    }
    if (!actions.newState.has_value())
    {
        return;
    }
    const ImuState state = *actions.newState;
    if (state == ImuState::LOST)
    {
        // TBD: raise the system error of the IMU; blocked by the system errors of diag.
        m_failedRetries = 0;
    }
    else if (state == ImuState::MEASURING)
    {
        m_readFailureLogged = false;
        if (m_state == ImuState::LOST)
        {
            // TBD: clear the system error of the IMU; blocked by the system errors of diag.
            m_logger.info() << "back: measuring again after " << m_failedRetries
                            << " failed retries";
        }
    }
    m_state = state;
    m_listener.onImuData(
        {.state = state, .time = m_time.now<time::LogicalClock>(), .measures = {}});
}

void ImuManager::logFailure(ImuStep step, std::string_view why, const Actions &actions)
{
    if (actions.newState == ImuState::LOST)
    {
        if (step == ImuStep::READ)
        {
            m_logger.warning() << "lost: " << READ_FAILURES
                               << " reads failed in a row, the last: " << why;
        }
        else
        {
            m_logger.warning() << "lost: " << imuStepName(step) << " failed: " << why;
        }
    }
    else if (actions.startRetry)
    {
        ++m_failedRetries;
        m_logger.debug() << "retry " << m_failedRetries << ": " << imuStepName(step)
                         << " failed: " << why;
    }
    else if (!m_readFailureLogged)
    {
        // At the rate of the samples, a flaky bus would flood the link of the logs: only the first
        // failed read since MEASURING is logged; each one still reaches the listener.
        m_readFailureLogged = true;
        m_logger.warning() << imuStepName(step) << " failed: " << why
                           << "; the next ones are not logged";
    }
}

void ImuManager::logCompass(ImuStep step)
{
    const StepResult result = m_backend.compassResult();
    if (result == StepResult::OK)
    {
        if (m_readsWithoutCompass.has_value())
        {
            // Back at a configure, the compass may have missed no read: the count is then left
            // out.
            if (*m_readsWithoutCompass == 0)
            {
                m_logger.info() << "compass back";
            }
            else
            {
                m_logger.info() << "compass back after " << *m_readsWithoutCompass
                                << " reads without it";
            }
            m_readsWithoutCompass.reset();
        }
        return;
    }
    // Checked at each read, at the rate of the samples: the run is logged at its start and at its
    // end only, as a line per read would flood the link of the logs. A compass that failed at a
    // configure is read again only after the next one, a compass that failed at a read at its
    // next turn: either way, the field is empty until a read of the compass ends OK.
    if (!m_readsWithoutCompass.has_value())
    {
        m_logger.warning() << "compass failed: " << stepResultName(result)
                           << "; the field stays empty until a read of the compass ends OK";
        m_readsWithoutCompass = 0;
    }
    if (step == ImuStep::READ)
    {
        ++*m_readsWithoutCompass;
    }
}

void ImuManager::storeDataReadyTime(time::TimePoint<time::LogicalClock> time)
{
    // A sequence lock with one writer, the interrupt of the data ready: the sequence is odd while
    // the words are written. The task, which never preempts the interrupt, reads them again when
    // the sequence moved meanwhile.
    const auto bits = static_cast<std::uint64_t>(time.time_since_epoch().count());
    const std::uint32_t sequence = m_timeSequence.load(std::memory_order_relaxed);
    m_timeSequence.store(sequence + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    m_timeLow.store(static_cast<std::uint32_t>(bits), std::memory_order_relaxed);
    m_timeHigh.store(static_cast<std::uint32_t>(bits >> WORD_BITS), std::memory_order_relaxed);
    m_timeSequence.store(sequence + 2, std::memory_order_release);
}

time::TimePoint<time::LogicalClock> ImuManager::loadDataReadyTime() const
{
    std::uint32_t before = 0;
    std::uint32_t after = 0;
    std::uint64_t bits = 0;
    do
    {
        before = m_timeSequence.load(std::memory_order_acquire);
        bits =
            (static_cast<std::uint64_t>(m_timeHigh.load(std::memory_order_relaxed)) << WORD_BITS) |
            m_timeLow.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        after = m_timeSequence.load(std::memory_order_relaxed);
    } while (before != after || (before & 1U) != 0);
    return time::TimePoint<time::LogicalClock>{
        time::Duration{static_cast<time::Duration::rep>(bits)}};
}

} // namespace quadrille::imu
