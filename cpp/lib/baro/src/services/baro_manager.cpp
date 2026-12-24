#include "baro/services/baro_manager.hpp"

#include "baro/constants/baro_timings.hpp"
#include "baro/models/baro_data.hpp"
#include "baro/services/abs_baro_backend.hpp"
#include "baro/services/abs_baro_listener.hpp"
#include "baro/services/baro_state_machine.hpp"
#include "baro/types/baro_event.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"
#include "diag/services/diag_manager.hpp"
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
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>

namespace quadrille::baro
{

namespace
{

    /** @brief How a step that passed its deadline failed, in the logs */
    constexpr std::string_view DEADLINE_PASSED = "deadline passed";

    /** @brief The rate of the samples, in Hz */
    constexpr std::uint16_t SAMPLE_HZ = 50;

    // Kept by the groups, not copied: static. Around the pressure at sea level, a count of 0.5 Pa
    // holds 84941 to 117708 Pa.
    constexpr std::array<telemetry::ChannelSpec, 1> PRESSURE_CHANNELS{
        {{.name = "p", .unit = "Pa", .scale = 0.5F, .offset = 101325.0F}}};
    constexpr std::array<telemetry::ChannelSpec, 1> TEMPERATURE_CHANNELS{
        {{.name = "t", .unit = "degC", .scale = 0.01F}}};

    /** @brief Publish a measure, if there is one */
    void publish(telemetry::TelemetryGroup &group,
                 act::os::Clock::time_point time,
                 const std::optional<float> &measure)
    {
        if (measure.has_value())
        {
            group.publish(time, {*measure});
        }
    }

} // namespace

BaroManager::BaroManager(time::Clocks clocks,
                         diag::DiagManager &diag,
                         telemetry::TelemetryNode &parent,
                         act::ao::AbsActiveObject<BaroEvent> &events,
                         AbsBaroBackend &backend,
                         AbsBaroListener &listener)
    : m_clocks(clocks),
      m_logger(diag.createLogger("baro")),
      m_events(events),
      m_backend(backend),
      m_listener(listener),
      m_node(parent.createNode("baro")),
      m_pressure(m_node.createGroup("pressure", SAMPLE_HZ, PRESSURE_CHANNELS)),
      m_temperature(m_node.createGroup("temperature", SAMPLE_HZ, TEMPERATURE_CHANNELS)),
      m_stepDeadline(clocks.system,
                     [this](act::timer::Timer::StartId start) { post(BaroStepDeadline{start}); }),
      m_readTimer(clocks.logical, [this](act::timer::Timer::StartId start) { postReadDue(start); }),
      m_retry(clocks.system, [this](act::timer::Timer::StartId start) { post(BaroRetry{start}); })
{
}

bool BaroManager::init()
{
    // Posted before the backend starts: nothing of the backend comes before the start in the
    // queue.
    post(BaroStart{});
    m_backend.start(*this);
    return true;
}

std::uint32_t BaroManager::missedSamples() const
{
    return m_machine.missedSamples();
}

void BaroManager::handle(const BaroEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void BaroManager::onStepDone(StepResult result)
{
    post(BaroStepDone{.result = result, .step = m_step.load(std::memory_order_relaxed)});
}

void BaroManager::post(const BaroEvent &event)
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(event);
    ACT_OS_ASSERT(isAccepted && "the queue of baro holds every event that can wait");
}

void BaroManager::postReadDue(act::timer::Timer::StartId start)
{
    // A wake-up: one at most waits, and its handling reads the logical time of the moment.
    if (m_readDueWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(BaroReadDue{start}))
    {
        // Refused, and counted by the object: the next read due is posted, so that baro does not
        // stall.
        m_readDueWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void BaroManager::take(const BaroStart & /*start*/)
{
    m_readTimer.startPeriodic(READ_PERIOD);
    apply(m_machine.start());
}

void BaroManager::take(const BaroStepDone &done)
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

void BaroManager::take(const BaroReadDue &readDue)
{
    // Cleared first: a read due from now on is posted, and is a sample of its own.
    m_readDueWaits.exchange(false, std::memory_order_acq_rel);
    // A call that a pass had taken when the timer was stopped or started again.
    if (!m_readTimer.isCurrent(readDue.start))
    {
        return;
    }
    // The time of the sample: the logical time when the thread takes the read due.
    const act::os::Clock::time_point time = m_clocks.logical.now();
    const Actions actions = m_machine.onReadDue();
    if (actions.startStep == BaroStep::READ)
    {
        m_sampleTime = time;
    }
    apply(actions);
}

void BaroManager::take(const BaroStepDeadline &deadline)
{
    // A call that a pass had taken when the step ended, or was aborted: the step is not late.
    if (!m_stepDeadline.isCurrent(deadline.start))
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

void BaroManager::take(const BaroRetry &retry)
{
    if (m_retry.isCurrent(retry.start))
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
    // A loop, not a call of itself: a step that fails at once is fed back to the machine, whose
    // actions are applied in turn.
    for (;;)
    {
        if (actions.abortStep)
        {
            abortStep();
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

void BaroManager::abortStep()
{
    m_backend.abort();
    m_stepDeadline.stop();
    // An end told before or during abort() carries the number of the step aborted: once it moves
    // on, that end is dropped, whether a next step starts or not.
    m_step.fetch_add(1);
}

StepResult BaroManager::callStep(BaroStep step)
{
    // Before the step starts, so that its end, told from an interrupt, carries the new number.
    m_step.fetch_add(1);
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
        m_listener.onBaroData({.state = state, .time = m_clocks.logical.now(), .measures = {}});
    }
    if (actions.sample != BaroStateMachine::Sample::NONE)
    {
        BaroData data{.state = m_machine.publicState(), .time = m_sampleTime, .measures = {}};
        if (actions.sample == BaroStateMachine::Sample::WITH_VALUES)
        {
            data.measures = m_backend.measures();
        }
        m_listener.onBaroData(data);
        publish(m_pressure, data.time, data.measures.pressure);
        publish(m_temperature, data.time, data.measures.temperature);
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
    else if (m_state == BaroState::MEASURING && !m_readFailureLogged)
    {
        // At the rate of the samples, a flaky bus would flood the link of the logs: only the first
        // failed read since MEASURING is logged; each one still reaches the listener. Before
        // MEASURING (a chip that has not measured yet) a failed read is expected, and not logged.
        m_readFailureLogged = true;
        m_logger.warning() << baroStepName(step) << " failed: " << why
                           << "; the next ones are not logged";
    }
}

} // namespace quadrille::baro
