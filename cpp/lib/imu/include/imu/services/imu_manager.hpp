#pragma once

#include "diag/services/logger.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/services/imu_correction.hpp"
#include "imu/services/imu_state_machine.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"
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
#include <optional>
#include <string_view>
#include <variant>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::imu
{

class AbsImuBackend;
class AbsImuListener;

/**
 * @brief The IMU: started, read at each data ready, watched, and recovered once lost, through
 *        ImuStateMachine over a backend; its data told to one listener, its measures published
 * @note The handler of an active object it is given: the interrupts of the backend, the calls of
 *       its timers and init() only post an event to it; the thread of the object feeds the events
 *       to the machine, in the order they came, and applies its actions. The listener is called
 *       from that thread only.
 * @note Under the node `imu` of telemetry, the groups `gyro` (rad/s, 1000 Hz), `accel` (m/s^2,
 *       1000 Hz) and `mag` (uT, 71 Hz), channels `x`, `y` and `z`, carry the measures told to the
 *       listener, at their time, published just after it is told. An empty measure, a failed read
 *       and a change of state publish nothing.
 */
class ImuManager : public act::foundation::AbsManager,
                   public act::ao::AbsActiveObjectHandler<ImuEvent>,
                   private AbsImuBackendListener
{
  public:
    /** @brief The events the object of imu holds: two of each kind, the call of a timer stopped
     *         since and the current one, while the handler keeps up within STEP_DEADLINE, the
     *         shortest delay of its timers; a program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<ImuEvent>;

    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<ImuEvent> + 1);

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the logical clock times the watchdog and the samples, the
     *        system clock the steps and the retries; each must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `imu` is made under, before the first
     *        configuration of telemetry is applied, else its groups are refused; its tree must
     *        outlive the manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param backend The chips of the IMU; must outlive the manager
     * @param listener Told each sample, each turn of the compass and each change of state; must
     *        outlive the manager
     * @param config What turns the measures of the backend into those of the drone; copied
     */
    ImuManager(time::Clocks clocks,
               diag::DiagManager &diag,
               telemetry::TelemetryNode &parent,
               act::ao::AbsActiveObject<ImuEvent> &events,
               AbsImuBackend &backend,
               AbsImuListener &listener,
               const ImuConfig &config);

    /** @brief Nothing special */
    ~ImuManager() override = default;

  public:
    /**
     * @brief Post the start, then start the backend; the IMU then starts in the thread of the
     *        object, by a probe
     * @note Called once, before the object starts. Whatever the chips answer, the IMU is started:
     *       one missing is LOST, and probed again until it answers.
     * @return false when the configuration is not valid, as isValid() says, or when the backend did
     *         not start, the reason logged; else true
     */
    bool init() override;

    /**
     * @brief Get how many data readies came while a read still ran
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
    void handle(const ImuEvent &event) override;

  private:
    using Actions = ImuStateMachine::Actions;

    /** @brief From the interrupt of the data ready: keep its time, then post it unless one waits */
    void onDataReady() override;

    /** @brief From the interrupt of the end of a step: post the result, with the number of the
     *         step */
    void onStepDone(StepResult result) override;

    /**
     * @brief Post an event that must not be lost: a refusal is an assertion, as the capacity holds
     *        every event that can wait
     * @param event The event
     */
    void post(const ImuEvent &event);

    /**
     * @brief Start the machine
     * @param start The start, posted by init()
     */
    void take(const ImuStart &start);

    /**
     * @brief Feed the end of the step to the machine, unless the step was aborted since
     * @param done The end, with the number of its step
     */
    void take(const ImuStepDone &done);

    /**
     * @brief Feed the data ready to the machine, with the time of the latest one; the next data
     *        ready is posted from now on
     * @param dataReady The data ready
     */
    void take(const ImuDataReady &dataReady);

    /**
     * @brief Feed the deadline of the step to the machine, unless its timer was stopped or started
     *        again since
     * @param deadline The call of the timer, with the number of its start
     */
    void take(const ImuStepDeadline &deadline);

    /**
     * @brief Feed the watchdog to the machine, unless it was stopped or started again since, and
     *        log the loss, or the failed retry when the IMU was lost already
     * @param watchdog The call of the watchdog, with the number of its start
     */
    void take(const ImuWatchdog &watchdog);

    /**
     * @brief Feed the retry to the machine, unless its timer was stopped or started again since
     * @param retry The call of the timer, with the number of its start
     */
    void take(const ImuRetry &retry);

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

    /** @brief Abort the step that runs, and make its number stale, so that its end is dropped if
     *         it came */
    void abortStep();

    /**
     * @brief Call a step of the backend, under a new number
     * @param step The step
     * @return OK if it started, else how it failed at once
     */
    [[nodiscard]] StepResult callStep(ImuStep step);

    /**
     * @brief Tell the listener the sample, the compass when the sample was its turn, and the new
     *        state of the actions, if any; publish the measures of the sample
     * @param actions The actions
     */
    void tell(const Actions &actions);

    /** @brief Tell the listener the compass, at its turn, with the time of the sample, then publish
     *         its field */
    void tellCompass();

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

    /**
     * @brief Write the time of a data ready; from its interrupt, the only writer
     * @param time The time, on the logical clock
     */
    void storeDataReadyTime(act::os::Clock::time_point time);

    /** @return The time of the last data ready */
    [[nodiscard]] act::os::Clock::time_point loadDataReadyTime() const;

  private:
    time::Clocks m_clocks;
    diag::Logger m_logger;
    act::ao::AbsActiveObject<ImuEvent> &m_events;
    AbsImuBackend &m_backend;
    AbsImuListener &m_listener;
    ImuStateMachine m_machine;

    telemetry::TelemetryNode m_node;   ///< `imu`, above the groups
    telemetry::TelemetryGroup m_gyro;  ///< The angular rate
    telemetry::TelemetryGroup m_accel; ///< The acceleration
    telemetry::TelemetryGroup m_mag;   ///< The magnetic field

    /** @brief Whether a data ready waits in the queue: set by its interrupt, cleared when it is
     *         handled or refused */
    std::atomic<bool> m_dataReadyWaits{false};
    /** @brief The number of the step that runs, or ran last: moved on by the thread of the object,
     *         its only writer, before each step and after each abort; read by the interrupt of the
     *         end, which comes once the step started, so after the number moved on */
    std::atomic<std::uint32_t> m_step{0};

    /** @brief The time of the last data ready, in two words: the boards have no 64-bit atomic.
     *         A sequence, odd while the interrupt writes them, says when a read is whole */
    std::atomic<std::uint32_t> m_timeSequence{0};
    std::atomic<std::uint32_t> m_timeLow{0};
    std::atomic<std::uint32_t> m_timeHigh{0};

    /** @brief The time of the data ready of the read that runs, or that ran last */
    act::os::Clock::time_point m_sampleTime;
    /** @brief Whether the configuration can be used: else, init() fails */
    bool m_isConfigValid;
    ImuCorrection m_correction;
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

    // The timers last: destroyed first, each waiting for its call in progress, before what the
    // calls use.
    act::timer::Timer m_stepDeadline; ///< STEP_DEADLINE, on the system clock
    act::timer::Timer m_watchdog;     ///< WATCHDOG, on the logical clock
    act::timer::Timer m_retry;        ///< RETRY_DELAY, on the system clock
};

} // namespace quadrille::imu
