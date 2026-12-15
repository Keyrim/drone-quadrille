#pragma once

#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::imu
{

/**
 * @brief The rules that start an IMU, watch it and recover it
 * @note Pure: no I/O, no time, no log. Its caller feeds it with the events, and applies the
 *       Actions that each one returns, in the order that Actions gives.
 */
class ImuStateMachine
{
  public:
    /** @brief What the machine is doing */
    enum class State : std::uint8_t
    {
        PROBING,     ///< A probe runs, or is to run
        CONFIGURING, ///< The configuration runs
        MEASURING,   ///< Configured: a read at each data ready, the watchdog running
        LOST         ///< Waiting for the next retry
    };

    /** @brief What to do with the watchdog */
    enum class TimerOrder : std::uint8_t
    {
        KEEP,  ///< Leave it as it is
        START, ///< Start it again from its full time
        STOP   ///< Stop it
    };

    /** @brief The sample to publish */
    enum class Sample : std::uint8_t
    {
        NONE,          ///< No sample
        WITH_VALUES,   ///< A sample with its values
        WITHOUT_VALUES ///< A sample whose values are missing, as its read failed
    };

    /**
     * @brief What the caller does after an event
     * @note Applied in this order, which is not that of the fields: abortStep, watchdog,
     *       startRetry, sample, newState, then startStep last. A step that fails at once is fed
     *       back to the machine as its end, a new event whose Actions are applied in turn: the
     *       sample and the new state of this event are told before them.
     */
    struct Actions
    {
        bool abortStep{false};                 ///< Abort the step that runs
        std::optional<ImuStep> startStep;      ///< Start this step
        TimerOrder watchdog{TimerOrder::KEEP}; ///< What to do with the watchdog
        bool startRetry{false};                ///< Start the countdown of the next retry
        Sample sample{Sample::NONE};           ///< The sample to publish
        std::optional<ImuState> newState;      ///< The new public state, when it changes
    };

    /**
     * @brief Start the IMU
     * @return The actions: probe, new state STARTING
     */
    [[nodiscard]] Actions start();

    /**
     * @brief The step that ran has ended
     * @param result How it ended
     * @return The actions; empty when no step runs
     */
    [[nodiscard]] Actions onStepDone(StepResult result);

    /**
     * @brief The step that runs took longer than its deadline
     * @return The actions, with the abort of the step; empty when no step runs
     */
    [[nodiscard]] Actions onStepDeadline();

    /**
     * @brief The IMU has a sample ready
     * @note The first one after a configuration tells the new state MEASURING, with its read.
     * @return The actions; empty unless measuring
     */
    [[nodiscard]] Actions onDataReady();

    /**
     * @brief No data ready came within the time of the watchdog
     * @return The actions; empty unless measuring
     */
    [[nodiscard]] Actions onWatchdog();

    /**
     * @brief The delay before the next retry is over
     * @return The actions; empty unless lost
     */
    [[nodiscard]] Actions onRetryDue();

    /** @return What the machine is doing */
    [[nodiscard]] State state() const;

    /** @return The state that the rest of the system sees: MEASURING from the first data ready
     *          after a configuration; once lost, LOST until then */
    [[nodiscard]] ImuState publicState() const;

    /** @return The step that runs, if any */
    [[nodiscard]] std::optional<ImuStep> stepRunning() const;

    /** @return The number of data readies that came while a read still ran */
    [[nodiscard]] std::uint32_t missedSamples() const;

  private:
    /** @brief Lose the IMU: stop the watchdog, plan the retry, tell the new state */
    void lose(Actions &actions);

    /** @brief A read failed: a sample without values, or the loss after too many in a row */
    void failRead(Actions &actions);

    /** @brief The step that ran failed: a failed read, or the loss of the IMU */
    void failStep(ImuStep step, Actions &actions);

    State m_state{State::LOST};
    ImuState m_publicState{ImuState::STARTING};
    std::optional<ImuStep> m_step;
    std::uint32_t m_failedReads{0};
    std::uint32_t m_missedSamples{0};
};

} // namespace quadrille::imu
