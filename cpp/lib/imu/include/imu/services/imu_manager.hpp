#pragma once

#include "diag/services/logger.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/services/imu_state_machine.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"
#include "worker/services/abs_worker_listener.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>
#include <cstdint>
#include <optional>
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

namespace quadrille::imu
{

class AbsImuBackend;
class AbsImuListener;

/**
 * @brief The IMU: started, read at each data ready, watched, and recovered once lost, through
 *        ImuStateMachine over a backend; its data told to one listener
 * @note The calls of the backend and of the countdowns only post their event and wake the task
 *       of its worker up; the task feeds the events to the machine and applies its actions. The
 *       listener is called from that task only.
 */
class ImuManager : public act::foundation::AbsManager,
                   private AbsImuBackendListener,
                   private worker::AbsWorkerListener
{
  public:
    /**
     * @brief Constructor
     * @param time The time: its logical clock times the watchdog and the samples, its system
     *        clock the steps and the retries; must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param worker The task that runs the IMU; must outlive the manager
     * @param backend The chips of the IMU; must outlive the manager
     * @param listener Told each sample and each change of state; must outlive the manager
     */
    ImuManager(time::TimeManager &time,
               diag::DiagManager &diag,
               worker::AbsWorker &worker,
               AbsImuBackend &backend,
               AbsImuListener &listener);

    /** @brief Nothing special */
    ~ImuManager() override = default;

  public:
    /**
     * @brief Start the worker, then the backend; the IMU then starts in the task, by a probe
     * @note Called once. Whatever the chips answer, the IMU is started: one missing is LOST, and
     *       probed again until it answers.
     * @return false when the worker or the backend did not start, the reason logged; else true
     */
    bool init() override;

    /**
     * @brief Get how many data readies came while a read still ran
     * @note From the task of its worker: from a call of the listener.
     * @return The samples missed since the start
     */
    [[nodiscard]] std::uint32_t missedSamples() const;

  private:
    using Actions = ImuStateMachine::Actions;

    /** @brief The value of m_stepDone when no step done is pending */
    static constexpr std::uint8_t NO_STEP_DONE = 0xFF;

    /** @brief From the interrupt of the data ready: keep its time, post it, wake the task */
    void onDataReady() override;

    /** @brief From the interrupt of the end of a step: post the result, wake the task */
    void onStepDone(StepResult result) override;

    /** @brief In the task: take the events posted, in this order: the start, the end of the step,
     *         its deadline, the data ready, the watchdog, the retry */
    void onWakeUp() override;

    /** @brief Called by the countdown of the step: post that the step passed its deadline */
    void postStepDeadline();

    /** @brief Called by the watchdog: post that no data ready came in time */
    void postWatchdog();

    /** @brief Called by the countdown of the retry: post that the retry is due */
    void postRetry();

    /** @brief Start the machine, if init() asked it */
    void takeStart();

    /** @brief Feed the end of the step to the machine, if one is pending */
    void takeStepDone();

    /** @brief Feed the deadline of the step to the machine, if it passed */
    void takeStepDeadline();

    /** @brief Feed the data ready to the machine, if one came */
    void takeDataReady();

    /** @brief Feed the watchdog to the machine, if it fired, and log the loss, or the failed
     *         retry when the IMU was lost already */
    void takeWatchdog();

    /** @brief Feed the retry to the machine, if it is due */
    void takeRetry();

    /**
     * @brief Feed the end of the step that runs to the machine, and log what it leads to
     * @param result How the step ended
     * @return The actions of the machine
     */
    [[nodiscard]] Actions endStep(StepResult result);

    /**
     * @brief Apply the actions of the machine: the abort, the watchdog, the retry, the listener,
     *        then the next step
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
    [[nodiscard]] StepResult callStep(ImuStep step);

    /**
     * @brief Tell the listener the sample and the new state of the actions, if any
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
    void logFailure(ImuStep step, std::string_view why, const Actions &actions);

    /**
     * @brief Log how the compass ended, after a configure or a read that ended OK
     * @param step The step that ended
     */
    void logCompass(ImuStep step);

    /** @brief Write the time of a data ready; from its interrupt, the only writer */
    void storeDataReadyTime(time::TimePoint<time::LogicalClock> time);

    /** @return The time of the last data ready */
    [[nodiscard]] time::TimePoint<time::LogicalClock> loadDataReadyTime() const;

  private:
    const time::TimeManager &m_time;
    diag::Logger m_logger;
    worker::AbsWorker &m_worker;
    AbsImuBackend &m_backend;
    AbsImuListener &m_listener;
    ImuStateMachine m_machine;
    time::Timeout m_stepDeadline; ///< STEP_DEADLINE, on the system clock
    time::Timeout m_watchdog;     ///< WATCHDOG, on the logical clock
    time::Timeout m_retry;        ///< RETRY_DELAY, on the system clock

    /** @brief The events posted to the task: set by the interrupts, the countdowns and init(),
     *         taken by the task */
    std::atomic<bool> m_startDue{false};
    std::atomic<std::uint8_t> m_stepDone{NO_STEP_DONE}; ///< The StepResult told, or NO_STEP_DONE
    std::atomic<bool> m_stepDeadlineDue{false};
    std::atomic<bool> m_dataReady{false};
    std::atomic<bool> m_watchdogDue{false};
    std::atomic<bool> m_retryDue{false};

    /** @brief The time of the last data ready, in two words: the boards have no 64-bit atomic.
     *         A sequence, odd while the interrupt writes them, says when a read is whole */
    std::atomic<std::uint32_t> m_timeSequence{0};
    std::atomic<std::uint32_t> m_timeLow{0};
    std::atomic<std::uint32_t> m_timeHigh{0};

    /** @brief The time of the data ready of the read that runs, or that ran last */
    time::TimePoint<time::LogicalClock> m_sampleTime;
    /** @brief The state last told to the listener */
    ImuState m_state{ImuState::STARTING};
    /** @brief The retries failed since the IMU was lost, a missing data ready included: the run
     *         being logged; reset at the loss */
    std::uint32_t m_failedRetries{0};
    /** @brief Whether a failed read was logged since MEASURING was reached: the next ones are
     *         not */
    bool m_readFailureLogged{false};
    /** @brief The reads without the compass since it failed: the run being logged; none while it
     *         answers */
    std::optional<std::uint32_t> m_readsWithoutCompass;
};

} // namespace quadrille::imu
