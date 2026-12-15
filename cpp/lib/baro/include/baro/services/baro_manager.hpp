#pragma once

#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/services/baro_state_machine.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"
#include "diag/services/logger.hpp"
#include "time/services/timeout.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"
#include "worker/services/abs_worker_listener.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>
#include <cstdint>
#include <string_view>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::worker
{
class AbsWorker;
} // namespace quadrille::worker

namespace quadrille::baro
{

class AbsBaroBackend;
class AbsBaroListener;

/**
 * @brief The barometer: started, read at each beat of a periodic call, and recovered once lost,
 *        through BaroStateMachine over a backend; its data told to one listener
 * @note The calls of the backend, of the countdowns and of the periodic call only post their
 *       event and wake the task of its worker up; the task feeds the events to the machine and
 *       applies its actions. The listener is called from that task only.
 */
class BaroManager : public act::foundation::AbsManager,
                    private AbsBaroBackendListener,
                    private worker::AbsWorkerListener
{
  public:
    /**
     * @brief Constructor
     * @param time The time: its logical clock times the reads and the samples, its system clock
     *        the steps and the retries; must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param worker The task that runs the barometer; must outlive the manager
     * @param backend The chip of the barometer; must outlive the manager
     * @param listener Told each sample and each change of state; must outlive the manager
     */
    BaroManager(time::TimeManager &time,
                diag::DiagManager &diag,
                worker::AbsWorker &worker,
                AbsBaroBackend &backend,
                AbsBaroListener &listener);

    /** @brief Nothing special */
    ~BaroManager() override = default;

  public:
    /**
     * @brief Start the worker, then the backend and the periodic call of the reads; the barometer
     *        then starts in the task, by a probe
     * @note Called once. Whatever the chip answers, the barometer is started: one missing is
     *       LOST, and probed again until it answers.
     * @return false when the worker did not start, the reason logged; else true
     */
    bool init() override;

    /**
     * @brief Get how many reads were due while a read still ran
     * @note From the task of its worker: from a call of the listener.
     * @return The samples missed since the start
     */
    [[nodiscard]] std::uint32_t missedSamples() const;

  private:
    using Actions = BaroStateMachine::Actions;

    /** @brief The value of m_stepDone when no step done is pending */
    static constexpr std::uint8_t NO_STEP_DONE = 0xFF;

    /** @brief From the interrupt of the end of a step: post the result, wake the task */
    void onStepDone(StepResult result) override;

    /** @brief In the task: take the events posted, in this order: the start, the end of the step,
     *         its deadline, the read due, the retry */
    void onWakeUp() override;

    /** @brief Called by the countdown of the step: post that the step passed its deadline */
    void postStepDeadline();

    /** @brief Called by the periodic call: post that a read is due */
    void postReadDue();

    /** @brief Called by the countdown of the retry: post that the retry is due */
    void postRetry();

    /** @brief Start the machine, if init() asked it */
    void takeStart();

    /** @brief Feed the end of the step to the machine, if one is pending */
    void takeStepDone();

    /** @brief Feed the deadline of the step to the machine, if it passed */
    void takeStepDeadline();

    /** @brief Feed the read due to the machine, if one is due, with the logical time taken now */
    void takeReadDue();

    /** @brief Feed the retry to the machine, if it is due */
    void takeRetry();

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

    /** @brief Abort the step that runs, and drop its end if it came */
    void abortStep();

    /**
     * @brief Call a step of the backend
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
    const time::TimeManager &m_time;
    diag::Logger m_logger;
    worker::AbsWorker &m_worker;
    AbsBaroBackend &m_backend;
    AbsBaroListener &m_listener;
    BaroStateMachine m_machine;
    time::Timeout m_stepDeadline; ///< STEP_DEADLINE, on the system clock
    time::Timer m_readTimer;      ///< READ_PERIOD, on the logical clock
    time::Timeout m_retry;        ///< RETRY_DELAY, on the system clock

    /** @brief The events posted to the task: set by the interrupt, the countdowns, the periodic
     *         call and init(), taken by the task */
    std::atomic<bool> m_startDue{false};
    std::atomic<std::uint8_t> m_stepDone{NO_STEP_DONE}; ///< The StepResult told, or NO_STEP_DONE
    std::atomic<bool> m_stepDeadlineDue{false};
    std::atomic<bool> m_readDue{false};
    std::atomic<bool> m_retryDue{false};

    /** @brief The logical time of the read due of the read that runs, or that ran last */
    time::TimePoint<time::LogicalClock> m_sampleTime;
    /** @brief The state last told to the listener */
    BaroState m_state{BaroState::STARTING};
    /** @brief The retries failed since the barometer was lost: the run being logged; reset at
     *         the loss */
    std::uint32_t m_failedRetries{0};
    /** @brief Whether a failed read was logged since MEASURING was reached: the next ones are
     *         not */
    bool m_readFailureLogged{false};
};

} // namespace quadrille::baro
