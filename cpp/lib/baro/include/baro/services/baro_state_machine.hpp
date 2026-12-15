#pragma once

#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::baro
{

/**
 * @brief The rules that start a barometer, watch it and recover it
 * @note Pure: no I/O, no time, no log. Its caller feeds it with the events, and applies the
 *       Actions that each one returns, in the order that Actions gives.
 */
class BaroStateMachine
{
  public:
    /** @brief What the machine is doing */
    enum class State : std::uint8_t
    {
        PROBING,     ///< A probe runs, or is to run
        CONFIGURING, ///< The configuration runs
        MEASURING,   ///< Configured: a read at each beat
        LOST         ///< Waiting for the next retry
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
     * @note Applied in this order, which is not that of the fields: abortStep, startRetry,
     *       newState, sample, then startStep last. A step that fails at once is fed back to the
     *       machine as its end, a new event whose Actions are applied in turn: the new state and
     *       the sample of this event are told before them.
     */
    struct Actions
    {
        bool abortStep{false};             ///< Abort the step that runs
        std::optional<BaroStep> startStep; ///< Start this step
        bool startRetry{false};            ///< Start the countdown of the next retry
        Sample sample{Sample::NONE};       ///< The sample to publish
        std::optional<BaroState> newState; ///< The new public state, when it changes
    };

    /**
     * @brief Start the barometer
     * @return The actions: probe, new state STARTING
     */
    [[nodiscard]] Actions start();

    /**
     * @brief The step that ran has ended
     * @note The first read that ends OK after a configuration tells the new state MEASURING,
     *       before its sample.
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
     * @brief The beat is due: a sample is to be read
     * @return The actions; empty unless measuring; with no read when one still runs, which counts
     *         a missed sample
     */
    [[nodiscard]] Actions onReadDue();

    /**
     * @brief The delay before the next retry is over
     * @return The actions; empty unless lost
     */
    [[nodiscard]] Actions onRetryDue();

    /** @return What the machine is doing */
    [[nodiscard]] State state() const;

    /** @return The state that the rest of the system sees: MEASURING from the first read that
     *          ends OK after a configuration; once lost, LOST until then */
    [[nodiscard]] BaroState publicState() const;

    /** @return The step that runs, if any */
    [[nodiscard]] std::optional<BaroStep> stepRunning() const;

    /** @return The number of beats that came while a read still ran */
    [[nodiscard]] std::uint32_t missedSamples() const;

  private:
    /** @brief Lose the barometer: plan the retry, tell the new state */
    void lose(Actions &actions);

    /** @brief A read failed: a sample without values, or the loss after too many in a row */
    void failRead(Actions &actions);

    /** @brief The step that ran failed: a failed read, or the loss of the barometer */
    void failStep(BaroStep step, Actions &actions);

    State m_state{State::LOST};
    BaroState m_publicState{BaroState::STARTING};
    std::optional<BaroStep> m_step;
    std::uint32_t m_failedReads{0};
    std::uint32_t m_missedSamples{0};
};

} // namespace quadrille::baro
