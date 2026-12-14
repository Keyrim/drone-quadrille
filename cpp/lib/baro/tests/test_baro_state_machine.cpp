#include "baro/constants/baro_timings.hpp"
#include "baro/services/baro_state_machine.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/baro_step.hpp"
#include "baro/types/step_result.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::baro
{
namespace
{

    using Actions = BaroStateMachine::Actions;
    using Sample = BaroStateMachine::Sample;
    using State = BaroStateMachine::State;

    /** @brief Whether nothing is asked */
    bool isEmpty(const Actions &actions)
    {
        return !actions.abortStep && !actions.startStep && !actions.startRetry &&
               actions.sample == Sample::NONE && !actions.newState;
    }

    /** @brief Run the start, the probe and the configuration, all successful */
    void measuring(BaroStateMachine &machine)
    {
        (void)machine.start();
        (void)machine.onStepDone(StepResult::OK);
        (void)machine.onStepDone(StepResult::OK);
    }

    /** @brief Lose the barometer at its start: a failed probe */
    void lost(BaroStateMachine &machine)
    {
        (void)machine.start();
        (void)machine.onStepDone(StepResult::NO_ANSWER);
    }

    /** @brief A read that runs and ends with this result */
    Actions read(BaroStateMachine &machine, StepResult result)
    {
        (void)machine.onReadDue();
        return machine.onStepDone(result);
    }

    /** @brief Fail the reads that come short of the loss; whether each gave a sample without values
     */
    bool failedReadsGiveNoValues(BaroStateMachine &machine)
    {
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            if (read(machine, StepResult::BUS_ERROR).sample != Sample::WITHOUT_VALUES)
            {
                return false;
            }
        }
        return true;
    }

    /** @brief Fail the reads that come short of the loss; whether each one asked nothing */
    bool failedReadsAskNothing(BaroStateMachine &machine)
    {
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            if (!isEmpty(read(machine, StepResult::NO_DATA)))
            {
                return false;
            }
        }
        return true;
    }

    TEST(BaroStateMachine, StartProbesAndTellsStarting)
    {
        BaroStateMachine machine;
        const Actions actions = machine.start();
        EXPECT_EQ(actions.startStep, BaroStep::PROBE);
        EXPECT_EQ(actions.newState, BaroState::STARTING);
        EXPECT_EQ(machine.state(), State::PROBING);
        EXPECT_EQ(machine.stepRunning(), BaroStep::PROBE);
    }

    TEST(BaroStateMachine, AProbeOkConfigures)
    {
        BaroStateMachine machine;
        (void)machine.start();
        const Actions actions = machine.onStepDone(StepResult::OK);
        EXPECT_EQ(actions.startStep, BaroStep::CONFIGURE);
        EXPECT_EQ(machine.state(), State::CONFIGURING);
        EXPECT_EQ(machine.stepRunning(), BaroStep::CONFIGURE);
    }

    TEST(BaroStateMachine, AConfigureOkMeasuresWithoutTellingIt)
    {
        BaroStateMachine machine;
        (void)machine.start();
        (void)machine.onStepDone(StepResult::OK);
        const Actions actions = machine.onStepDone(StepResult::OK);
        EXPECT_TRUE(isEmpty(actions));
        EXPECT_EQ(machine.state(), State::MEASURING);
        EXPECT_EQ(machine.publicState(), BaroState::STARTING);
        EXPECT_FALSE(machine.stepRunning());
    }

    TEST(BaroStateMachine, AReadDueWhileMeasuringStartsARead)
    {
        BaroStateMachine machine;
        measuring(machine);
        const Actions actions = machine.onReadDue();
        EXPECT_EQ(actions.startStep, BaroStep::READ);
        EXPECT_FALSE(actions.newState);
        EXPECT_EQ(machine.stepRunning(), BaroStep::READ);
    }

    TEST(BaroStateMachine, AReadDueOutsideMeasuringDoesNothing)
    {
        BaroStateMachine probing;
        (void)probing.start();
        EXPECT_TRUE(isEmpty(probing.onReadDue()));
        EXPECT_EQ(probing.stepRunning(), BaroStep::PROBE);

        BaroStateMachine configuring;
        (void)configuring.start();
        (void)configuring.onStepDone(StepResult::OK);
        EXPECT_TRUE(isEmpty(configuring.onReadDue()));
        EXPECT_EQ(configuring.stepRunning(), BaroStep::CONFIGURE);

        BaroStateMachine losing;
        lost(losing);
        EXPECT_TRUE(isEmpty(losing.onReadDue()));
        EXPECT_FALSE(losing.stepRunning());
        EXPECT_EQ(losing.missedSamples(), 0U);
    }

    TEST(BaroStateMachine, AReadDueWhileAReadRunsIsMissed)
    {
        BaroStateMachine machine;
        measuring(machine);
        (void)machine.onReadDue();
        const Actions second = machine.onReadDue();
        EXPECT_FALSE(second.startStep);
        EXPECT_TRUE(isEmpty(second));
        EXPECT_EQ(machine.missedSamples(), 1U);
    }

    TEST(BaroStateMachine, TheFirstReadOkTellsMeasuringThenTheSample)
    {
        BaroStateMachine machine;
        measuring(machine);
        (void)machine.onReadDue();
        const Actions actions = machine.onStepDone(StepResult::OK);
        EXPECT_EQ(actions.newState, BaroState::MEASURING);
        EXPECT_EQ(actions.sample, Sample::WITH_VALUES);
        EXPECT_EQ(machine.publicState(), BaroState::MEASURING);
        EXPECT_FALSE(machine.stepRunning());

        // The next one tells the sample only.
        const Actions next = read(machine, StepResult::OK);
        EXPECT_FALSE(next.newState);
        EXPECT_EQ(next.sample, Sample::WITH_VALUES);
    }

    TEST(BaroStateMachine, AFailedReadWhileMeasuringGivesASampleWithoutValues)
    {
        BaroStateMachine machine;
        measuring(machine);
        (void)read(machine, StepResult::OK);
        const Actions actions = read(machine, StepResult::NO_DATA);
        EXPECT_EQ(actions.sample, Sample::WITHOUT_VALUES);
        EXPECT_FALSE(actions.newState);
        EXPECT_EQ(machine.state(), State::MEASURING);
    }

    TEST(BaroStateMachine, ReadFailuresInARowLoseTheBarometer)
    {
        BaroStateMachine machine;
        measuring(machine);
        (void)read(machine, StepResult::OK);
        EXPECT_TRUE(failedReadsGiveNoValues(machine));
        const Actions actions = read(machine, StepResult::BUS_ERROR);
        EXPECT_EQ(actions.newState, BaroState::LOST);
        EXPECT_EQ(actions.sample, Sample::NONE);
        EXPECT_TRUE(actions.startRetry);
        EXPECT_EQ(machine.state(), State::LOST);
        EXPECT_EQ(machine.publicState(), BaroState::LOST);
    }

    TEST(BaroStateMachine, FailedReadsNotInARowDoNotLose)
    {
        BaroStateMachine machine;
        measuring(machine);
        (void)read(machine, StepResult::OK);
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            (void)read(machine, StepResult::NO_DATA);
        }
        (void)read(machine, StepResult::OK);
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            (void)read(machine, StepResult::NO_DATA);
        }
        EXPECT_EQ(machine.state(), State::MEASURING);
        EXPECT_EQ(machine.publicState(), BaroState::MEASURING);
    }

    TEST(BaroStateMachine, FailedReadsBeforeMeasuringAreNotTold)
    {
        BaroStateMachine machine;
        measuring(machine);
        EXPECT_TRUE(failedReadsAskNothing(machine));
        EXPECT_EQ(machine.publicState(), BaroState::STARTING);
        const Actions actions = read(machine, StepResult::NO_DATA);
        EXPECT_EQ(actions.newState, BaroState::LOST);
        EXPECT_EQ(actions.sample, Sample::NONE);
        EXPECT_TRUE(actions.startRetry);
        EXPECT_EQ(machine.state(), State::LOST);
    }

    TEST(BaroStateMachine, AFailedProbeOrConfigureLoses)
    {
        BaroStateMachine probing;
        (void)probing.start();
        const Actions probe = probing.onStepDone(StepResult::WRONG_DEVICE);
        EXPECT_EQ(probe.newState, BaroState::LOST);
        EXPECT_TRUE(probe.startRetry);
        EXPECT_EQ(probing.state(), State::LOST);

        BaroStateMachine configuring;
        (void)configuring.start();
        (void)configuring.onStepDone(StepResult::OK);
        const Actions configure = configuring.onStepDone(StepResult::BUS_STUCK);
        EXPECT_EQ(configure.newState, BaroState::LOST);
        EXPECT_TRUE(configure.startRetry);
        EXPECT_EQ(configuring.state(), State::LOST);
    }

    TEST(BaroStateMachine, AStepPastItsDeadlineIsAbortedAndFails)
    {
        BaroStateMachine probing;
        (void)probing.start();
        const Actions probe = probing.onStepDeadline();
        EXPECT_TRUE(probe.abortStep);
        EXPECT_EQ(probe.newState, BaroState::LOST);
        EXPECT_TRUE(probe.startRetry);
        EXPECT_FALSE(probing.stepRunning());

        BaroStateMachine configuring;
        (void)configuring.start();
        (void)configuring.onStepDone(StepResult::OK);
        const Actions configure = configuring.onStepDeadline();
        EXPECT_TRUE(configure.abortStep);
        EXPECT_EQ(configure.newState, BaroState::LOST);
        EXPECT_FALSE(configuring.stepRunning());

        BaroStateMachine reading;
        measuring(reading);
        (void)read(reading, StepResult::OK);
        (void)reading.onReadDue();
        const Actions late = reading.onStepDeadline();
        EXPECT_TRUE(late.abortStep);
        EXPECT_EQ(late.sample, Sample::WITHOUT_VALUES);
        EXPECT_FALSE(reading.stepRunning());
    }

    TEST(BaroStateMachine, ARetryDueProbesAgain)
    {
        BaroStateMachine machine;
        lost(machine);
        const Actions retry = machine.onRetryDue();
        EXPECT_EQ(retry.startStep, BaroStep::PROBE);
        EXPECT_FALSE(retry.newState);
        EXPECT_EQ(machine.state(), State::PROBING);
        EXPECT_EQ(machine.publicState(), BaroState::LOST);
        const Actions failed = machine.onStepDone(StepResult::NO_ANSWER);
        EXPECT_FALSE(failed.newState);
        EXPECT_TRUE(failed.startRetry);
    }

    TEST(BaroStateMachine, ARetryStaysLostUntilAReadEndsOk)
    {
        BaroStateMachine machine;
        lost(machine);
        (void)machine.onRetryDue();
        (void)machine.onStepDone(StepResult::OK);
        const Actions configured = machine.onStepDone(StepResult::OK);
        EXPECT_FALSE(configured.newState);
        EXPECT_EQ(machine.publicState(), BaroState::LOST);

        const Actions failed = read(machine, StepResult::NO_DATA);
        EXPECT_FALSE(failed.newState);
        EXPECT_EQ(failed.sample, Sample::NONE);
        EXPECT_EQ(machine.publicState(), BaroState::LOST);

        const Actions ok = read(machine, StepResult::OK);
        EXPECT_EQ(ok.newState, BaroState::MEASURING);
        EXPECT_EQ(ok.sample, Sample::WITH_VALUES);
        EXPECT_EQ(machine.publicState(), BaroState::MEASURING);
    }

    TEST(BaroStateMachine, AStepDoneWithNoStepRunningDoesNothing)
    {
        BaroStateMachine machine;
        measuring(machine);
        EXPECT_TRUE(isEmpty(machine.onStepDone(StepResult::OK)));
        EXPECT_TRUE(isEmpty(machine.onStepDone(StepResult::NO_DATA)));
        EXPECT_TRUE(isEmpty(machine.onStepDeadline()));
        EXPECT_TRUE(isEmpty(machine.onRetryDue()));
        EXPECT_EQ(machine.state(), State::MEASURING);
    }

} // namespace
} // namespace quadrille::baro
