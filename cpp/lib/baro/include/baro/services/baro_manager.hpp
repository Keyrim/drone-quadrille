#pragma once

#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/services/baro_state_machine.hpp"
#include "baro/types/baro_event.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"
#include "diag/services/logger.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <variant>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::baro
{

class AbsBaroBackend;
class AbsBaroListener;

/**
 * @brief The barometer: started, read at each beat of a periodic timer, and recovered once lost,
 *        through BaroStateMachine over a backend; its data told to one listener, its measures
 *        published
 * @note The handler of an active object it is given: the interrupt of the backend, the calls of
 *       its timers and init() only post an event to it; the thread of the object feeds the events
 *       to the machine, in the order they came, and applies its actions. The listener is called
 *       from that thread only.
 * @note Under the node `baro` of telemetry, the groups `pressure` (channel `p`, Pa) and
 *       `temperature` (channel `t`, degC), 50 Hz, carry the measures told to the listener, at
 *       their time, published just after it is told. An empty measure, a failed read and a change
 *       of state publish nothing.
 */
class BaroManager : public act::foundation::AbsManager,
                    public act::ao::AbsActiveObjectHandler<BaroEvent>,
                    private AbsBaroBackendListener
{
  public:
    /** @brief The events the object of baro holds: two of each kind, the call of a timer stopped
     *         since and the current one, while the handler keeps up within STEP_DEADLINE, the
     *         shortest delay of its timers; a program declares its object with it. The read due is
     *         a wake-up, kept at one by a flag: it does not fill the queue */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<BaroEvent>;

    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<BaroEvent> + 1);

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the logical clock times the reads and the samples, the
     *        system clock the steps and the retries; each must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `baro` is made under, before the first
     *        configuration of telemetry is applied, else its groups are refused; its tree must
     *        outlive the manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param backend The chip of the barometer; must outlive the manager
     * @param listener Told each sample and each change of state; must outlive the manager
     */
    BaroManager(time::Clocks clocks,
                diag::DiagManager &diag,
                telemetry::TelemetryNode &parent,
                act::ao::AbsActiveObject<BaroEvent> &events,
                AbsBaroBackend &backend,
                AbsBaroListener &listener);

    /** @brief Nothing special */
    ~BaroManager() override = default;

  public:
    /**
     * @brief Post the start, then start the backend; the barometer then starts in the thread of
     *        the object, by a probe, and the periodic timer of the reads with it
     * @note Called once, before the object starts. Whatever the chip answers, the barometer is
     *       started: one missing is LOST, and probed again until it answers.
     * @return true; nothing that a retry cannot mend fails here
     */
    bool init() override;

    /**
     * @brief Get how many reads were due while a read still ran
     * @note From the thread of the object: from a call of the listener.
     * @return The samples missed since the start
     */
    [[nodiscard]] std::uint32_t missedSamples() const;

    /**
     * @brief Handle an event, in the thread of the object, in the order they came
     * @note A call of a timer stopped or started again since, and the end of a step aborted
     *       since, are dropped.
     * @param event The event
     */
    void handle(const BaroEvent &event) override;

  private:
    using Actions = BaroStateMachine::Actions;

    /** @brief From the interrupt of the end of a step: post the result, with the number of the
     *         step */
    void onStepDone(StepResult result) override;

    /**
     * @brief Post an event that must not be lost: a refusal is an assertion, as the capacity holds
     *        every event that can wait
     * @param event The event
     */
    void post(const BaroEvent &event);

    /**
     * @brief From the call of the read timer: post the read due unless one waits
     * @note A wake-up: a refusal is counted by the object, and clears the flag, so that the next
     *       read due is posted.
     * @param start The number of the start of the call
     */
    void postReadDue(act::timer::Timer::StartId start);

    /**
     * @brief Start the periodic timer of the reads, then the machine
     * @param start The start, posted by init()
     */
    void take(const BaroStart &start);

    /**
     * @brief Feed the end of the step to the machine, unless the step was aborted since
     * @param done The end, with the number of its step
     */
    void take(const BaroStepDone &done);

    /**
     * @brief Feed the read due to the machine, with the logical time taken now, unless the timer
     *        was stopped or started again since
     * @param readDue The call of the timer, with the number of its start
     */
    void take(const BaroReadDue &readDue);

    /**
     * @brief Feed the deadline of the step to the machine, unless its timer was stopped or started
     *        again since
     * @param deadline The call of the timer, with the number of its start
     */
    void take(const BaroStepDeadline &deadline);

    /**
     * @brief Feed the retry to the machine, unless its timer was stopped or started again since
     * @param retry The call of the timer, with the number of its start
     */
    void take(const BaroRetry &retry);

    /**
     * @brief Feed the end of the step that runs to the machine, and log what it leads to
     * @param result How the step ended
     * @return The actions of the machine
     */
    [[nodiscard]] Actions endStep(StepResult result);

    /**
     * @brief Apply the actions of the machine: the abort, the retry, the listener, then the next
     *        step
     * @note A step that fails at once is fed back to the machine as its end, and its actions
     *       applied in turn.
     * @param actions The actions
     */
    void apply(Actions actions);

    /** @brief Abort the step that runs, and make its number stale, so that its end is dropped if
     *         it came */
    void abortStep();

    /**
     * @brief Call a step of the backend, under a new number
     * @param step The step
     * @return OK if it started, else how it failed at once
     */
    [[nodiscard]] StepResult callStep(BaroStep step);

    /**
     * @brief Tell the listener the new state and the sample of the actions, if any, in this order
     * @param actions The actions
     */
    void tell(const Actions &actions);

    /**
     * @brief Log a failed step: the loss it leads to, a failed retry, or the first failed read
     *        since MEASURING was reached
     * @param step The step
     * @param why How it failed
     * @param actions What it leads to
     */
    void logFailure(BaroStep step, std::string_view why, const Actions &actions);

  private:
    time::Clocks m_clocks;
    diag::Logger m_logger;
    act::ao::AbsActiveObject<BaroEvent> &m_events;
    AbsBaroBackend &m_backend;
    AbsBaroListener &m_listener;
    BaroStateMachine m_machine;

    /** @brief The number of the step that runs, or ran last: moved on by the thread of the object,
     *         its only writer, before each step and after each abort; read by the interrupt of the
     *         end, which comes once the step started, so after the number moved on */
    std::atomic<std::uint32_t> m_step{0};

    telemetry::TelemetryNode m_node;         ///< `baro`, above the groups
    telemetry::TelemetryGroup m_pressure;    ///< The pressure
    telemetry::TelemetryGroup m_temperature; ///< The temperature

    /** @brief Whether a read due waits in the queue: set by the call of the read timer, cleared
     *         when it is handled or refused */
    std::atomic<bool> m_readDueWaits{false};

    /** @brief The time of the read due of the read that runs, or that ran last */
    act::os::Clock::time_point m_sampleTime;
    /** @brief The state last told to the listener */
    BaroState m_state{BaroState::STARTING};
    /** @brief The retries failed since the barometer was lost: the run being logged; reset at
     *         the loss */
    std::uint32_t m_failedRetries{0};
    /** @brief Whether a failed read was logged since MEASURING was reached: the next ones are
     *         not */
    bool m_readFailureLogged{false};

    // The timers last: destroyed first, each waiting for its call in progress, before what the
    // calls use.
    act::timer::Timer m_stepDeadline; ///< STEP_DEADLINE, on the system clock
    act::timer::Timer m_readTimer;    ///< READ_PERIOD, on the logical clock
    act::timer::Timer m_retry;        ///< RETRY_DELAY, on the system clock
};

} // namespace quadrille::baro
