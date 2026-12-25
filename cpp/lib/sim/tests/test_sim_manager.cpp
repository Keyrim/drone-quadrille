#include "sim/services/sim_manager.hpp"

#include "drone_link_player.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/types/step_result.hpp"
#include "sim/constants/sim_timings.hpp"
#include "sim/models/sim_config.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/models/step_welcome.hpp"
#include "sim/services/abs_step_queue.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/join_result.hpp"
#include "sim/types/link_state.hpp"
#include "sim/types/step_frame_kind.hpp"
#include "sim/utilities/step_socket_name.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""ns;
    using std::chrono_literals::operator""s;
    using Duration = act::os::Clock::duration;

    /** @brief The longest a test waits for what must come */
    constexpr std::chrono::seconds PATIENCE{5};

    /** @brief A time for a thread that would still empty the queues to do so */
    constexpr std::chrono::milliseconds QUIET{3 * IDLE_PERIOD};

    /** @brief Wait until the link of a manager leaves JOINED, at most for PATIENCE
     *  @return Its state then */
    LinkState endOf(const SimManager &sim)
    {
        const auto end = std::chrono::steady_clock::now() + PATIENCE;
        while (sim.linkState() == LinkState::JOINED && std::chrono::steady_clock::now() < end)
        {
            std::this_thread::sleep_for(1ms);
        }
        return sim.linkState();
    }

    /** @brief Refuse the drone that connects to a transport, as a Gazebo of another version does;
     *         it is waited for until its init() returns */
    void refuseVersion(AbsStepTransport &gazebo, const std::future<bool> &init)
    {
        std::unique_ptr<StepChannel> channel;
        while (channel == nullptr && init.wait_for(1ms) != std::future_status::ready)
        {
            channel = gazebo.accept();
        }
        ASSERT_NE(channel, nullptr);
        StepHello hello;
        EXPECT_EQ(channel->receive(hello, PATIENCE), StepChannel::ReceiveResult::OK);
        EXPECT_EQ(channel->send(StepWelcome{.result = JoinResult::OTHER_VERSION}),
                  StepChannel::SendResult::OK);
    }

    /** @brief A queue that counts how many times it is emptied, after a time */
    class CountingQueue final : public AbsStepQueue
    {
      public:
        bool runUntilIdle() override
        {
            std::this_thread::sleep_for(length);
            count.fetch_add(1);
            return false;
        }

        std::chrono::milliseconds length{0}; ///< How long it takes; set before the steps start
        std::atomic<int> count{0};
    };

    /** @brief A listener of the backend of the IMU, that counts the samples */
    class CountingImuListener final : public imu::AbsImuBackendListener
    {
      public:
        void onDataReady() override
        {
            samples.fetch_add(1);
        }

        void onStepDone(imu::StepResult /*result*/) override
        {
        }

        std::atomic<int> samples{0};
    };

    class SimManagerTest : public ::testing::Test
    {
      protected:
        /** @brief The time of the logical timers */
        Duration logicalNow()
        {
            return m_sim.logicalTimers().now().time_since_epoch();
        }

        /** @brief Record the time of a call of a timer, in a step */
        void onTimer(act::timer::Timer::StartId /*start*/)
        {
            m_calls.push_back(logicalNow());
        }

        DroneLinkPlayer m_gazebo;
        CountingQueue m_queue;
        CountingImuListener m_imu;
        std::vector<Duration> m_calls;       ///< Read once the step is answered
        SimManager m_sim{m_gazebo.config()}; ///< Last: destroyed first, with its thread
    };

    TEST_F(SimManagerTest, InitFailsWithoutGazebo)
    {
        SimManager alone{{.drone = DroneLinkPlayer::NewDrone(), .gazeboTimeout = 100ms}};
        EXPECT_EQ(alone.linkState(), LinkState::NOT_JOINED);

        EXPECT_FALSE(alone.init());

        EXPECT_EQ(alone.linkState(), LinkState::NO_GAZEBO);
    }

    TEST_F(SimManagerTest, InitFailsWhenGazeboDoesNotAnswer)
    {
        // It listens, and never greets.
        SimConfig config = m_gazebo.config();
        config.gazeboTimeout = 1ms;
        SimManager ignored{config};

        EXPECT_FALSE(ignored.init());

        EXPECT_EQ(ignored.linkState(), LinkState::NO_GAZEBO);
    }

    TEST_F(SimManagerTest, InitWaitsForGazebo)
    {
        const std::string drone = DroneLinkPlayer::NewDrone();
        SimManager early{{.drone = drone}};
        std::future<bool> init = std::async(std::launch::async, [&early] { return early.init(); });
        std::this_thread::sleep_for(200ms);

        DroneLinkPlayer late{drone};

        EXPECT_TRUE(late.greetUntil(std::move(init), 0ms));
        EXPECT_EQ(early.linkState(), LinkState::JOINED);
    }

    TEST_F(SimManagerTest, InitFailsOnAnotherStep)
    {
        EXPECT_FALSE(m_gazebo.join(m_sim, 0ms, 4ms));

        EXPECT_EQ(m_sim.linkState(), LinkState::WRONG_STEP);
        // It left: Gazebo waits for no answer of it.
        EXPECT_FALSE(m_gazebo.answer().has_value());
        EXPECT_FALSE(m_gazebo.hasDrone());
    }

    TEST_F(SimManagerTest, InitFailsWhenAnotherProgramHasTheDrone)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        SimManager second{m_gazebo.config()};

        EXPECT_FALSE(m_gazebo.join(second, 0ms));

        EXPECT_EQ(second.linkState(), LinkState::BUSY);
        EXPECT_EQ(m_sim.linkState(), LinkState::JOINED);
        EXPECT_TRUE(m_gazebo.step(1ms).has_value());
    }

    TEST_F(SimManagerTest, InitFailsOnAnotherVersion)
    {
        const std::string drone = DroneLinkPlayer::NewDrone();
        UnixStepTransport other{stepSocketNameOf(drone)};
        ASSERT_EQ(other.listen(), AbsStepTransport::ListenResult::OK);
        SimManager sim{{.drone = drone}};
        std::future<bool> init = std::async(std::launch::async, [&sim] { return sim.init(); });

        refuseVersion(other, init);

        EXPECT_FALSE(init.get());
        EXPECT_EQ(sim.linkState(), LinkState::OTHER_VERSION);
    }

    TEST_F(SimManagerTest, TheLogicalTimersStartAtTheFirstTimeOfGazebo)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 5s));

        EXPECT_EQ(m_sim.linkState(), LinkState::JOINED);
        EXPECT_EQ(logicalNow(), Duration{5s});
    }

    TEST_F(SimManagerTest, AStepIsAnsweredBeforeTheStepsStart)
    {
        ASSERT_EQ(m_sim.imuBackend().start(m_imu), imu::AbsImuBackend::StartResult::OK);
        ASSERT_TRUE(m_gazebo.join(m_sim, 1500ms));

        // Cut to the microsecond, that of the logical clock.
        const std::optional<StepAnswer> answer = m_gazebo.step(2'000'001'999ns);

        EXPECT_TRUE(answer.has_value());
        EXPECT_EQ(logicalNow(), Duration{std::chrono::microseconds{2'000'001}});
        EXPECT_EQ(m_imu.samples, 0);
    }

    TEST_F(SimManagerTest, AStepWithoutCommandIsAnswered)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        m_sim.startSteps({});

        const std::optional<StepAnswer> answer = m_gazebo.step(1ms);

        ASSERT_TRUE(answer.has_value());
        EXPECT_FALSE(answer.value_or(StepAnswer{.hasSpeeds = true}).hasSpeeds);
    }

    TEST_F(SimManagerTest, ATimeThatMovesOnCallsEachDeadlineInTheWay)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        // Made once the manager is: a timer is destroyed before its manager.
        act::timer::Timer timer{m_sim.logicalTimers(),
                                [this](act::timer::Timer::StartId start) { onTimer(start); }};
        timer.startPeriodic(10ms);

        ASSERT_TRUE(m_gazebo.step(35ms).has_value());

        EXPECT_EQ(m_calls, (std::vector<Duration>{Duration{10ms}, Duration{20ms}, Duration{30ms}}));
    }

    TEST_F(SimManagerTest, ATimeThatGoesBackCallsNothing)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 100ms));
        act::timer::Timer timer{m_sim.logicalTimers(),
                                [this](act::timer::Timer::StartId start) { onTimer(start); }};
        timer.startOnce(10ms);

        ASSERT_TRUE(m_gazebo.step(50ms).has_value());

        EXPECT_EQ(logicalNow(), Duration{100ms});
        EXPECT_TRUE(m_calls.empty());

        ASSERT_TRUE(m_gazebo.step(110ms).has_value());
        EXPECT_EQ(m_calls, (std::vector<Duration>{Duration{110ms}}));
    }

    TEST_F(SimManagerTest, TheLastWaitIsThatOfTheLastFrame)
    {
        m_queue.length = 2ms;
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        m_sim.startSteps({m_queue});
        ASSERT_TRUE(m_gazebo.step(1ms).has_value());
        EXPECT_EQ(m_sim.lastWaitNs(), 0);

        ASSERT_TRUE(m_gazebo.step(2ms).has_value());

        EXPECT_GE(m_sim.lastWaitNs(), std::chrono::nanoseconds{1ms}.count());
    }

    TEST_F(SimManagerTest, NoTimeIsTakenAfterStop)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));

        m_sim.stop();

        EXPECT_EQ(m_sim.linkState(), LinkState::NOT_JOINED);
        // The link has ended: this is what stops the rotors.
        EXPECT_FALSE(m_gazebo.step(1s).has_value());
        EXPECT_FALSE(m_gazebo.hasDrone());
        EXPECT_EQ(logicalNow(), Duration{0ms});
    }

    TEST_F(SimManagerTest, StopIsSafeWithoutInitAndTwice)
    {
        SimManager alone{{.drone = DroneLinkPlayer::NewDrone()}};
        alone.stop();
        EXPECT_EQ(alone.linkState(), LinkState::NOT_JOINED);

        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        m_sim.stop();
        m_sim.stop();
        EXPECT_EQ(m_sim.linkState(), LinkState::NOT_JOINED);
    }

    TEST_F(SimManagerTest, AResetEndsTheLink)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        m_sim.startSteps({m_queue});
        ASSERT_TRUE(m_gazebo.step(1ms).has_value());

        m_gazebo.end(StepFrameKind::WORLD_RESET);

        ASSERT_EQ(endOf(m_sim), LinkState::WORLD_RESET);
        const int count = m_queue.count;
        std::this_thread::sleep_for(QUIET);
        EXPECT_EQ(m_queue.count, count);
        m_sim.stop();
        // Why it ended stays known.
        EXPECT_EQ(m_sim.linkState(), LinkState::WORLD_RESET);
    }

    TEST_F(SimManagerTest, AnAnswerTooLateEndsTheLink)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));

        m_gazebo.end(StepFrameKind::TOO_LATE);

        EXPECT_EQ(endOf(m_sim), LinkState::TOO_LATE);
    }

    TEST_F(SimManagerTest, AStepTooLongIsToldTooLate)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
        std::promise<void> isRunning;
        act::timer::Timer timer{m_sim.logicalTimers(), [&isRunning](act::timer::Timer::StartId) {
                                    isRunning.set_value();
                                    std::this_thread::sleep_for(50ms);
                                }};
        timer.startOnce(1ms);
        m_gazebo.send(1ms);
        ASSERT_EQ(isRunning.get_future().wait_for(PATIENCE), std::future_status::ready);

        m_gazebo.end(StepFrameKind::TOO_LATE);

        // The answer finds the link closed: why it ended is read all the same.
        EXPECT_EQ(endOf(m_sim), LinkState::TOO_LATE);
    }

    TEST_F(SimManagerTest, TheEndOfGazeboIsSeen)
    {
        auto gazebo = std::make_unique<DroneLinkPlayer>();
        SimManager sim{gazebo->config()};
        ASSERT_TRUE(gazebo->join(sim, 0ms));

        gazebo.reset();

        EXPECT_EQ(endOf(sim), LinkState::GAZEBO_GONE);
    }

} // namespace
} // namespace quadrille::sim
