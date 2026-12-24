#include "imu/services/imu_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "imu/constants/imu_timings.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/imu_state_machine.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>

namespace quadrille::imu
{

namespace
{

    /** @brief The bits of a word of the time of a data ready */
    constexpr unsigned WORD_BITS = 32;

    /** @brief How a step that passed its deadline failed, in the logs */
    constexpr std::string_view DEADLINE_PASSED = "deadline passed";

    /** @brief The rate of the samples, in Hz */
    constexpr std::uint16_t SAMPLE_HZ = 1000;

    /** @brief The rate of the turns of the compass, in Hz */
    constexpr std::uint16_t COMPASS_HZ = 71;

    /**
     * @brief The channels of a vector
     * @param unit Their unit
     * @param scale Their scale, which holds the full scale of the sensor in a count, its correction
     *              included
     */
    constexpr std::array<telemetry::ChannelSpec, 3> axesOf(const char *unit, float scale)
    {
        return {{{.name = "x", .unit = unit, .scale = scale},
                 {.name = "y", .unit = unit, .scale = scale},
                 {.name = "z", .unit = unit, .scale = scale}}};
    }

    // Kept by the groups, not copied: static.
    constexpr auto GYRO_CHANNELS = axesOf("rad/s", 0.0011F);
    constexpr auto ACCEL_CHANNELS = axesOf("m/s^2", 0.005F);
    constexpr auto MAG_CHANNELS = axesOf("uT", 0.01F);

    /** @brief Publish a measure, if there is one */
    void publish(telemetry::TelemetryGroup &group,
                 act::os::Clock::time_point time,
                 const std::optional<Vector3> &measure)
    {
        if (measure.has_value())
        {
            group.publish(time, {measure->x, measure->y, measure->z});
        }
    }

    /** @brief Get a duration in whole milliseconds, for the logs */
    std::int64_t toMilliseconds(act::os::Clock::duration duration)
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    }

} // namespace

ImuManager::ImuManager(time::Clocks clocks,
                       diag::DiagManager &diag,
                       telemetry::TelemetryNode &parent,
                       act::ao::AbsActiveObject<ImuEvent> &events,
                       AbsImuBackend &backend,
                       AbsImuListener &listener,
                       const ImuConfig &config)
    : m_clocks(clocks),
      m_logger(diag.createLogger("imu")),
      m_events(events),
      m_backend(backend),
      m_listener(listener),
      m_node(parent.createNode("imu")),
      m_gyro(m_node.createGroup("gyro", SAMPLE_HZ, GYRO_CHANNELS)),
      m_accel(m_node.createGroup("accel", SAMPLE_HZ, ACCEL_CHANNELS)),
      m_mag(m_node.createGroup("mag", COMPASS_HZ, MAG_CHANNELS)),
      m_isConfigValid(isValid(config)),
      m_correction(config),
      m_stepDeadline(clocks.system,
                     [this](act::timer::Timer::StartId start) { post(ImuStepDeadline{start}); }),
      m_watchdog(clocks.logical,
                 [this](act::timer::Timer::StartId start) { post(ImuWatchdog{start}); }),
      m_retry(clocks.system, [this](act::timer::Timer::StartId start) { post(ImuRetry{start}); })
{
}

bool ImuManager::init()
{
    if (!m_isConfigValid)
    {
        m_logger.error() << "not started: the configuration of the measures is not valid";
        return false;
    }
    // Posted before the backend starts: its first data ready comes after the start in the queue.
    post(ImuStart{});
    if (m_backend.start(*this) != AbsImuBackend::StartResult::OK)
    {
        m_logger.error() << "not started: no data ready";
        return false;
    }
    return true;
}

std::uint32_t ImuManager::missedSamples() const
{
    return m_machine.missedSamples();
}

void ImuManager::handle(const ImuEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void ImuManager::onDataReady()
{
    storeDataReadyTime(m_clocks.logical.now());
    // A wake-up: one at most waits, and its handling reads the time of the latest data ready.
    if (m_dataReadyWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(ImuDataReady{}))
    {
        // Refused, and counted by the object: the next data ready is posted, so that imu does not
        // stall.
        m_dataReadyWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void ImuManager::onStepDone(StepResult result)
{
    post(ImuStepDone{.result = result, .step = m_step.load(std::memory_order_relaxed)});
}

void ImuManager::post(const ImuEvent &event)
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(event);
    ACT_OS_ASSERT(isAccepted && "the queue of imu holds every event that can wait");
}

void ImuManager::take(const ImuStart & /*start*/)
{
    apply(m_machine.start());
}

void ImuManager::take(const ImuStepDone &done)
{
    // The end of a step aborted since, told before or during its abort: never taken as the end of
    // the step that runs.
    if (done.step != m_step.load(std::memory_order_relaxed))
    {
        return;
    }
    m_stepDeadline.stop();
    apply(endStep(done.result));
}

void ImuManager::take(const ImuDataReady & /*dataReady*/)
{
    // Cleared first: a data ready from now on is posted, and is a sample of its own.
    m_dataReadyWaits.exchange(false, std::memory_order_acq_rel);
    const act::os::Clock::time_point time = loadDataReadyTime();
    const Actions actions = m_machine.onDataReady();
    if (actions.startStep == ImuStep::READ)
    {
        m_sampleTime = time;
    }
    apply(actions);
}

void ImuManager::take(const ImuStepDeadline &deadline)
{
    // A call that a pass had taken when the step ended, or was aborted: the step is not late.
    if (!m_stepDeadline.isCurrent(deadline.start))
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

void ImuManager::take(const ImuWatchdog &watchdog)
{
    // A call that a pass had taken when a data ready fed the watchdog, or stopped it.
    if (!m_watchdog.isCurrent(watchdog.start))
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

void ImuManager::take(const ImuRetry &retry)
{
    if (m_retry.isCurrent(retry.start))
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
                m_watchdog.startOnce(WATCHDOG);
                break;
            case ImuStateMachine::TimerOrder::STOP:
                m_watchdog.stop();
                break;
        }
        if (actions.startRetry)
        {
            m_retry.startOnce(RETRY_DELAY);
        }
        tell(actions);
        if (!actions.startStep.has_value())
        {
            return;
        }
        const StepResult result = callStep(*actions.startStep);
        if (result == StepResult::OK)
        {
            m_stepDeadline.startOnce(STEP_DEADLINE);
            return;
        }
        actions = endStep(result);
    }
}

void ImuManager::abortStep()
{
    m_backend.abort();
    m_stepDeadline.stop();
    // An end told before or during abort() carries the number of the step aborted: once it moves
    // on, that end is dropped, whether a next step starts or not.
    m_step.fetch_add(1);
}

StepResult ImuManager::callStep(ImuStep step)
{
    // Before the step starts, so that its end, told from an interrupt, carries the new number.
    m_step.fetch_add(1);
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
            const ImuMeasures raw = m_backend.measures();
            if (raw.angularRate.has_value())
            {
                data.measures.angularRate = m_correction.angularRate(*raw.angularRate);
            }
            if (raw.acceleration.has_value())
            {
                data.measures.acceleration = m_correction.acceleration(*raw.acceleration);
            }
        }
        m_listener.onImuData(data);
        publish(m_gyro, data.time, data.measures.angularRate);
        publish(m_accel, data.time, data.measures.acceleration);
        if (actions.sample == ImuStateMachine::Sample::WITH_VALUES && m_backend.isCompassTurn())
        {
            tellCompass();
        }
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
    m_listener.onImuData({.state = state, .time = m_clocks.logical.now(), .measures = {}});
}

void ImuManager::tellCompass()
{
    CompassData data{.state = CompassState::LOST, .time = m_sampleTime, .magneticField = {}};
    if (m_backend.compassResult() == StepResult::OK)
    {
        data.state = CompassState::MEASURING;
        const std::optional<Vector3> raw = m_backend.magneticField();
        if (raw.has_value())
        {
            data.magneticField = m_correction.magneticField(*raw);
        }
    }
    m_listener.onCompassData(data);
    publish(m_mag, data.time, data.magneticField);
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

void ImuManager::storeDataReadyTime(act::os::Clock::time_point time)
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

act::os::Clock::time_point ImuManager::loadDataReadyTime() const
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
    return act::os::Clock::time_point{
        act::os::Clock::duration{static_cast<act::os::Clock::rep>(bits)}};
}

} // namespace quadrille::imu
