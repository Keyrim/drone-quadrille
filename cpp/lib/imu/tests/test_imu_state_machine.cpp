#include "imu/constants/imu_timings.hpp"
#include "imu/services/imu_state_machine.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/imu_step.hpp"
#include "imu/types/step_result.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::imu
{
namespace
{

    using Actions = ImuStateMachine::Actions;
    using Sample = ImuStateMachine::Sample;
    using State = ImuStateMachine::State;
    using TimerOrder = ImuStateMachine::TimerOrder;

    /** @brief Whether nothing is asked */
    bool isEmpty(const Actions &actions)
    {
        return !actions.abortStep && !actions.startStep && actions.watchdog == TimerOrder::KEEP &&
               !actions.startRetry && actions.sample == Sample::NONE && !actions.newState;
    }

    /** @brief Run the start, the probe and the configuration, all successful */
    void measuring(ImuStateMachine &machine)
    {
        (void)machine.start();
        (void)machine.onStepDone(StepResult::OK);
        (void)machine.onStepDone(StepResult::OK);
    }

    /** @brief Lose the IMU at its start: a failed probe */
    void lost(ImuStateMachine &machine)
    {
        (void)machine.start();
        (void)machine.onStepDone(StepResult::NO_ANSWER);
    }

    TEST(ImuStateMachine, StartsByProbing)
    {
        ImuStateMachine machine;
        const Actions actions = machine.start();
        EXPECT_EQ(actions.startStep, ImuStep::PROBE);
        EXPECT_EQ(actions.newState, ImuState::STARTING);
        EXPECT_EQ(machine.state(), State::PROBING);
        EXPECT_EQ(machine.stepRunning(), ImuStep::PROBE);
    }

    TEST(ImuStateMachine, ProbeThenConfigureThenMeasure)
    {
        ImuStateMachine machine;
        (void)machine.start();
        const Actions probed = machine.onStepDone(StepResult::OK);
        EXPECT_EQ(probed.startStep, ImuStep::CONFIGURE);
        EXPECT_EQ(machine.state(), State::CONFIGURING);
        // Configured: measuring, but MEASURING is told at the first data ready.
        const Actions configured = machine.onStepDone(StepResult::OK);
        EXPECT_FALSE(configured.newState);
        EXPECT_EQ(configured.watchdog, TimerOrder::START);
        EXPECT_FALSE(configured.startStep);
        EXPECT_EQ(machine.state(), State::MEASURING);
        EXPECT_EQ(machine.publicState(), ImuState::STARTING);
        const Actions first = machine.onDataReady();
        EXPECT_EQ(first.newState, ImuState::MEASURING);
        EXPECT_EQ(first.startStep, ImuStep::READ);
        EXPECT_EQ(machine.publicState(), ImuState::MEASURING);
    }

    TEST(ImuStateMachine, ADataReadyReads)
    {
        ImuStateMachine machine;
        measuring(machine);
        const Actions actions = machine.onDataReady();
        EXPECT_EQ(actions.startStep, ImuStep::READ);
        EXPECT_EQ(actions.watchdog, TimerOrder::START);
        EXPECT_EQ(actions.newState, ImuState::MEASURING);
        EXPECT_EQ(machine.stepRunning(), ImuStep::READ);
    }

    TEST(ImuStateMachine, AReadGivesASampleWithValues)
    {
        ImuStateMachine machine;
        measuring(machine);
        (void)machine.onDataReady();
        const Actions actions = machine.onStepDone(StepResult::OK);
        EXPECT_EQ(actions.sample, Sample::WITH_VALUES);
        EXPECT_FALSE(machine.stepRunning());
    }

    TEST(ImuStateMachine, DataReadyDuringAReadIsMissed)
    {
        ImuStateMachine machine;
        measuring(machine);
        (void)machine.onDataReady();
        const Actions second = machine.onDataReady();
        EXPECT_FALSE(second.startStep);
        EXPECT_FALSE(second.newState);
        EXPECT_EQ(second.watchdog, TimerOrder::START);
        EXPECT_EQ(machine.missedSamples(), 1U);
    }

    TEST(ImuStateMachine, AFailedReadGivesASampleWithoutValues)
    {
        ImuStateMachine machine;
        measuring(machine);
        (void)machine.onDataReady();
        const Actions actions = machine.onStepDone(StepResult::NO_ANSWER);
        EXPECT_EQ(actions.sample, Sample::WITHOUT_VALUES);
        EXPECT_EQ(machine.state(), State::MEASURING);
    }

    TEST(ImuStateMachine, ThreeFailedReadsInARowLoseIt)
    {
        ImuStateMachine machine;
        measuring(machine);
        Actions actions;
        for (std::uint32_t i = 0; i < READ_FAILURES; ++i)
        {
            (void)machine.onDataReady();
            actions = machine.onStepDone(StepResult::BUS_ERROR);
        }
        EXPECT_EQ(actions.newState, ImuState::LOST);
        EXPECT_EQ(actions.sample, Sample::NONE);
        EXPECT_EQ(actions.watchdog, TimerOrder::STOP);
        EXPECT_TRUE(actions.startRetry);
        EXPECT_EQ(machine.state(), State::LOST);
    }

    TEST(ImuStateMachine, FailedReadsNotInARowKeepMeasuring)
    {
        ImuStateMachine machine;
        measuring(machine);
        for (const StepResult result : {StepResult::NO_ANSWER,
                                        StepResult::NO_ANSWER,
                                        StepResult::OK,
                                        StepResult::NO_ANSWER,
                                        StepResult::NO_ANSWER})
        {
            (void)machine.onDataReady();
            (void)machine.onStepDone(result);
        }
        EXPECT_EQ(machine.state(), State::MEASURING);
    }

    TEST(ImuStateMachine, AFailedProbeLosesIt)
    {
        ImuStateMachine machine;
        (void)machine.start();
        const Actions actions = machine.onStepDone(StepResult::WRONG_DEVICE);
        EXPECT_EQ(actions.newState, ImuState::LOST);
        EXPECT_TRUE(actions.startRetry);
        EXPECT_EQ(machine.state(), State::LOST);
    }

    TEST(ImuStateMachine, AFailedConfigureLosesIt)
    {
        ImuStateMachine machine;
        (void)machine.start();
        (void)machine.onStepDone(StepResult::OK);
        const Actions actions = machine.onStepDone(StepResult::BUS_STUCK);
        EXPECT_EQ(actions.newState, ImuState::LOST);
        EXPECT_TRUE(actions.startRetry);
        EXPECT_EQ(machine.state(), State::LOST);
    }

    TEST(ImuStateMachine, ADeadlineAbortsTheStep)
    {
        ImuStateMachine probing;
        (void)probing.start();
        const Actions probe = probing.onStepDeadline();
        EXPECT_TRUE(probe.abortStep);
        EXPECT_EQ(probe.newState, ImuState::LOST);
        EXPECT_FALSE(probing.stepRunning());

        ImuStateMachine configuring;
        (void)configuring.start();
        (void)configuring.onStepDone(StepResult::OK);
        const Actions configure = configuring.onStepDeadline();
        EXPECT_TRUE(configure.abortStep);
        EXPECT_EQ(configure.newState, ImuState::LOST);
        EXPECT_TRUE(configure.startRetry);
        EXPECT_FALSE(configuring.stepRunning());

        ImuStateMachine reading;
        measuring(reading);
        (void)reading.onDataReady();
        const Actions read = reading.onStepDeadline();
        EXPECT_TRUE(read.abortStep);
        EXPECT_EQ(read.sample, Sample::WITHOUT_VALUES);
        EXPECT_FALSE(reading.stepRunning());
    }

    TEST(ImuStateMachine, TheWatchdogLosesIt)
    {
        ImuStateMachine idle;
        measuring(idle);
        const Actions lostIdle = idle.onWatchdog();
        EXPECT_EQ(lostIdle.newState, ImuState::LOST);
        EXPECT_FALSE(lostIdle.abortStep);
        EXPECT_EQ(lostIdle.watchdog, TimerOrder::STOP);
        EXPECT_TRUE(lostIdle.startRetry);

        ImuStateMachine reading;
        measuring(reading);
        (void)reading.onDataReady();
        const Actions lostReading = reading.onWatchdog();
        EXPECT_TRUE(lostReading.abortStep);
        EXPECT_EQ(lostReading.newState, ImuState::LOST);
        EXPECT_FALSE(reading.stepRunning());
    }

    TEST(ImuStateMachine, ARetryProbesAndStaysLost)
    {
        ImuStateMachine machine;
        lost(machine);
        const Actions retry = machine.onRetryDue();
        EXPECT_EQ(retry.startStep, ImuStep::PROBE);
        EXPECT_FALSE(retry.newState);
        EXPECT_EQ(machine.publicState(), ImuState::LOST);
        const Actions failed = machine.onStepDone(StepResult::NO_ANSWER);
        EXPECT_FALSE(failed.newState);
        EXPECT_TRUE(failed.startRetry);
    }

    TEST(ImuStateMachine, PlugBackMeasuresAgain)
    {
        ImuStateMachine machine;
        lost(machine);
        (void)machine.onRetryDue();
        (void)machine.onStepDone(StepResult::OK);
        const Actions configured = machine.onStepDone(StepResult::OK);
        EXPECT_FALSE(configured.newState);
        EXPECT_EQ(machine.publicState(), ImuState::LOST);
        const Actions first = machine.onDataReady();
        EXPECT_EQ(first.newState, ImuState::MEASURING);
        EXPECT_EQ(machine.publicState(), ImuState::MEASURING);
    }

    TEST(ImuStateMachine, TheFailedReadsAreForgottenOnTheWayBack)
    {
        ImuStateMachine machine;
        measuring(machine);
        // One failed read short of the loss, then the loss by the watchdog.
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            (void)machine.onDataReady();
            (void)machine.onStepDone(StepResult::NO_ANSWER);
        }
        const Actions lost = machine.onWatchdog();
        ASSERT_EQ(lost.newState, ImuState::LOST);

        (void)machine.onRetryDue();
        (void)machine.onStepDone(StepResult::OK);
        (void)machine.onStepDone(StepResult::OK);
        const Actions back = machine.onDataReady();
        ASSERT_EQ(back.newState, ImuState::MEASURING);

        // The first failed read after the way back counts from zero: a sample, not the loss.
        const Actions failed = machine.onStepDone(StepResult::NO_ANSWER);
        EXPECT_EQ(failed.sample, Sample::WITHOUT_VALUES);
        EXPECT_FALSE(failed.newState);
        EXPECT_EQ(machine.state(), State::MEASURING);
        EXPECT_EQ(machine.publicState(), ImuState::MEASURING);
    }

    TEST(ImuStateMachine, NoDataReadyAfterARetryStaysLost)
    {
        ImuStateMachine machine;
        lost(machine);
        (void)machine.onRetryDue();
        (void)machine.onStepDone(StepResult::OK);
        const Actions configured = machine.onStepDone(StepResult::OK);
        EXPECT_FALSE(configured.newState);
        EXPECT_EQ(configured.watchdog, TimerOrder::START);
        const Actions watchdog = machine.onWatchdog();
        EXPECT_FALSE(watchdog.newState);
        EXPECT_EQ(watchdog.watchdog, TimerOrder::STOP);
        EXPECT_TRUE(watchdog.startRetry);
        EXPECT_EQ(machine.state(), State::LOST);
        EXPECT_EQ(machine.publicState(), ImuState::LOST);
    }

    TEST(ImuStateMachine, EventsOutOfPlaceDoNothing)
    {
        ImuStateMachine idle;
        measuring(idle);
        EXPECT_TRUE(isEmpty(idle.onStepDone(StepResult::OK)));
        EXPECT_TRUE(isEmpty(idle.onRetryDue()));
        EXPECT_TRUE(isEmpty(idle.onStepDeadline()));
        EXPECT_EQ(idle.state(), State::MEASURING);

        ImuStateMachine probing;
        (void)probing.start();
        EXPECT_TRUE(isEmpty(probing.onDataReady()));
        EXPECT_TRUE(isEmpty(probing.onWatchdog()));
        EXPECT_EQ(probing.state(), State::PROBING);
    }

} // namespace
} // namespace quadrille::imu
