#include "sim/services/sim_esc_backend.hpp"

#include "esc/constants/esc_timings.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "gazebo_player.hpp"
#include "motor_recorder.hpp"
#include "sim/models/sim_motors.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/utilities/sim_motors_of.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object_handler.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <gz/msgs/actuators.pb.h>
#include <gz/transport/Node.hh>

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using esc::EscCommands;
    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using Duration = GazeboPlayer::Duration;
    using Speeds = MotorRecorder::Speeds;
    using StartResult = esc::AbsEscBackend::StartResult;
    using SendResult = esc::AbsEscBackend::SendResult;

    /** @brief The topic of the speeds in these tests: their own, out of the way of a running Gazebo
     */
    const std::string MOTOR_TOPIC = "/quadrille/test/esc/motor_speed";

    constexpr double MAX_SPEED = 800.0; ///< The highest speed of the tests, in rad/s

    /** @brief The time of Gazebo when the drone starts: far from zero, as in a simulation that runs
     */
    constexpr Duration START = 5s;

    constexpr EscCommands COMMANDS{0.0F, 0.25F, 0.5F, 1.0F}; ///< One command per motor
    const Speeds SPEEDS{0.0, 200.0, 400.0, 800.0};           ///< The same, times MAX_SPEED
    const Speeds STOPS{0.0, 0.0, 0.0, 0.0};                  ///< The four motors stopped

    /** @brief The commands that wait for a step, at most */
    constexpr std::size_t CAPACITY = 8;

    /** @brief Give the tests a partition of their own, before any thread of gz-transport, as in
     *         test_sim_manager.cpp */
    void useOwnPartition()
    {
        const std::string partition = "quadrille_test_" + std::to_string(::getpid());
        // NOLINTBEGIN(concurrency-mt-unsafe,misc-include-cleaner)
        ::setenv("GZ_PARTITION", partition.c_str(), 1);
        ::setenv("GZ_IP", "127.0.0.1", 1);
        // NOLINTEND(concurrency-mt-unsafe,misc-include-cleaner)
    }

    /** @brief The control loop of these tests: sends the commands posted to it, in a step */
    class SendingLoop final : public act::ao::AbsActiveObjectHandler<EscCommands>
    {
      public:
        explicit SendingLoop(esc::AbsEscBackend &esc)
            : m_esc(esc)
        {
        }

        void handle(const EscCommands &commands) override
        {
            results.push_back(m_esc.send(commands));
            sent.fetch_add(1);
        }

        std::vector<SendResult> results;  ///< What each send() returned; read between two steps
        std::atomic<std::size_t> sent{0}; ///< The commands sent, read at any time

      private:
        esc::AbsEscBackend &m_esc;
    };

    class SimEscBackendTest : public testing::Test
    {
      protected:
        static void SetUpTestSuite()
        {
            useOwnPartition();
        }

        void SetUp() override
        {
            ASSERT_TRUE(initAtStart(m_sim));
            m_events.start(m_loop);
            m_sim.startSteps({m_events});
        }

        void TearDown() override
        {
            // Before what the steps call is destroyed; then the stops that it sends are heard,
            // before what hears them is.
            m_sim.stop();
            EXPECT_TRUE(m_motors.settle());
        }

        /** @brief Start a manager while Gazebo publishes START, as it does when it runs */
        bool initAtStart(SimManager &sim)
        {
            std::atomic<bool> publishing{true};
            std::thread gazebo{[this, &publishing] {
                while (publishing)
                {
                    m_gazebo.clock(START);
                    std::this_thread::sleep_for(10ms);
                }
            }};
            const bool isStarted = sim.init();
            publishing = false;
            gazebo.join();
            return isStarted;
        }

        /** @brief Make the step at a time after START, and hear what it sent */
        bool stepAt(Duration time)
        {
            m_gazebo.clock(START + time);
            return m_motors.settle();
        }

        /** @brief Send COMMANDS in the step at a time after START, and hear their speeds */
        bool sendAt(Duration time)
        {
            return m_events.postEvent(COMMANDS) && stepAt(time);
        }

        /** @brief Wait until the loop sent a number of commands, at most for a few seconds */
        bool waitUntilSent(std::size_t count)
        {
            const auto end = std::chrono::steady_clock::now() + 5s;
            while (m_loop.sent.load() < count)
            {
                if (std::chrono::steady_clock::now() >= end)
                {
                    return false;
                }
                std::this_thread::yield();
            }
            return true;
        }

        /** @brief The backend, as a program gets it */
        [[nodiscard]] esc::AbsEscBackend &backend()
        {
            return m_sim.escBackend();
        }

        GazeboPlayer m_gazebo;
        MotorRecorder m_motors{MOTOR_TOPIC};
        SimManager m_sim{{.clockTopic = GazeboPlayer::CLOCK_TOPIC,
                          .motors = {.topic = MOTOR_TOPIC, .maxSpeed = MAX_SPEED}}};
        SendingLoop m_loop{m_sim.escBackend()};
        StepActiveObject<EscCommands, CAPACITY> m_events;
    };

    TEST_F(SimEscBackendTest, StartNeedsATopic)
    {
        SimManager noMotors{{.clockTopic = GazeboPlayer::CLOCK_TOPIC}};
        ASSERT_TRUE(initAtStart(noMotors));
        EXPECT_EQ(noMotors.escBackend().start(), StartResult::NO_OUTPUT);
        noMotors.stop();
        // No clock is on its way to it any more when it is destroyed.
        ASSERT_TRUE(m_motors.settle());

        EXPECT_EQ(backend().start(), StartResult::OK);
        EXPECT_EQ(backend().start(), StartResult::BUSY);
    }

    TEST_F(SimEscBackendTest, InitFailsOnATopicOfTheMotorsThatIsRefused)
    {
        // A space: no name of a topic. Gazebo runs, so only the topic can make it fail.
        SimManager refused{
            {.clockTopic = GazeboPlayer::CLOCK_TOPIC,
             .motors = {.topic = "/quadrille/test/motor speed", .maxSpeed = MAX_SPEED}}};

        EXPECT_FALSE(initAtStart(refused));

        refused.stop();
        // No clock is on its way to it any more when it is destroyed.
        ASSERT_TRUE(m_motors.settle());
    }

    TEST_F(SimEscBackendTest, SendsTheSpeeds)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_TRUE(stepAt(1ms));
        EXPECT_TRUE(m_motors.heard().empty());

        ASSERT_TRUE(sendAt(2ms));

        EXPECT_EQ(m_loop.results, (std::vector<SendResult>{SendResult::OK}));
        EXPECT_EQ(m_motors.heard(), (std::vector<Speeds>{SPEEDS}));
    }

    TEST_F(SimEscBackendTest, StopsAfterTheHold)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_TRUE(sendAt(0ms));

        ASSERT_TRUE(stepAt(29ms));
        EXPECT_EQ(m_motors.heard(), (std::vector<Speeds>{SPEEDS}));
        EXPECT_EQ(backend().silences(), 0U);

        ASSERT_TRUE(stepAt(31ms));
        EXPECT_EQ(m_motors.heard(), (std::vector<Speeds>{SPEEDS, STOPS}));
        EXPECT_EQ(backend().silences(), 1U);

        ASSERT_TRUE(stepAt(60ms));
        EXPECT_EQ(m_motors.heard(), (std::vector<Speeds>{SPEEDS, STOPS}));
        EXPECT_EQ(backend().silences(), 1U);
    }

    TEST_F(SimEscBackendTest, ACommandStartsItAgain)
    {
        constexpr std::size_t commands = 10;
        ASSERT_EQ(backend().start(), StartResult::OK);

        for (std::size_t k = 1; k <= commands; ++k)
        {
            ASSERT_TRUE(sendAt(k * 20ms));
        }

        EXPECT_EQ(m_motors.heard(), std::vector<Speeds>(commands, SPEEDS));
        EXPECT_EQ(backend().silences(), 0U);
    }

    TEST_F(SimEscBackendTest, NothingWhilePaused)
    {
        constexpr int publications = 50;
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_TRUE(sendAt(0ms));

        // A paused Gazebo sends the same time, here for longer than the hold in real time.
        for (int k = 0; k < publications; ++k)
        {
            ASSERT_TRUE(stepAt(0ms));
            std::this_thread::sleep_for(2ms);
        }

        EXPECT_EQ(m_motors.heard(), (std::vector<Speeds>{SPEEDS}));
        EXPECT_EQ(backend().silences(), 0U);
    }

    TEST_F(SimEscBackendTest, ZerosWhenTheProgramStops)
    {
        SimManager silent{{.clockTopic = GazeboPlayer::CLOCK_TOPIC,
                           .motors = {.topic = MOTOR_TOPIC, .maxSpeed = MAX_SPEED}}};
        ASSERT_TRUE(initAtStart(silent));
        ASSERT_EQ(silent.escBackend().start(), StartResult::OK);
        silent.stop();
        ASSERT_TRUE(m_motors.settle());
        EXPECT_TRUE(m_motors.heard().empty());

        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_TRUE(sendAt(0ms));

        m_sim.stop();
        m_sim.stop();
        ASSERT_TRUE(stepAt(60ms));

        EXPECT_EQ(m_motors.heard(), (std::vector<Speeds>{SPEEDS, STOPS}));
        EXPECT_EQ(backend().silences(), 0U);
    }

    TEST_F(SimEscBackendTest, NothingTurnsAfterAStopAmongTheCommands)
    {
        // The program stops while the loop sends, each millisecond of a Gazebo that runs fast.
        constexpr int steps = 500;
        constexpr std::size_t before = 10;
        ASSERT_EQ(backend().start(), StartResult::OK);
        act::timer::Timer loop{m_sim.logicalTimers(), [this](act::timer::Timer::StartId) {
                                   static_cast<void>(m_events.postEvent(COMMANDS));
                               }};
        loop.startPeriodic(1ms);
        for (int k = 1; k <= steps; ++k)
        {
            m_gazebo.clock(START + k * 1ms);
        }
        ASSERT_TRUE(waitUntilSent(before));

        m_sim.stop();
        ASSERT_TRUE(m_motors.settle());

        const std::vector<Speeds> heard = m_motors.heard();
        EXPECT_EQ(heard.back(), STOPS);
        EXPECT_EQ(std::ranges::count(heard, STOPS), 1);
    }

    TEST_F(SimEscBackendTest, ACommandAfterTheStopIsRefused)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        m_sim.stop();

        // From the thread of the test: no step runs any more.
        EXPECT_EQ(backend().send(COMMANDS), SendResult::FAILED);

        ASSERT_TRUE(m_motors.settle());
        EXPECT_TRUE(m_motors.heard().empty());
    }

    TEST_F(SimEscBackendTest, NothingIsSentBeforeTheStart)
    {
        ASSERT_TRUE(sendAt(0ms));

        EXPECT_EQ(m_loop.results, (std::vector<SendResult>{SendResult::FAILED}));
        EXPECT_TRUE(m_motors.heard().empty());
    }

    /** @brief The backend alone, in the thread of the test, with a topic that stops working */
    class SimEscFailureTest : public testing::Test
    {
      protected:
        static void SetUpTestSuite()
        {
            useOwnPartition();
        }

        act::timer::ManualTimerManager m_logical;
        SimEscBackend m_backend{m_logical};
        gz::transport::Node m_node;
        gz::transport::Node::Publisher m_working{
            m_node.Advertise<gz::msgs::Actuators>(MOTOR_TOPIC)};
        gz::transport::Node::Publisher m_broken; ///< Of no topic: it publishes nothing
    };

    TEST_F(SimEscFailureTest, StartNeedsAHighestSpeed)
    {
        for (const double maxSpeed : {0.0,
                                      -MAX_SPEED,
                                      std::numeric_limits<double>::infinity(),
                                      std::numeric_limits<double>::quiet_NaN()})
        {
            m_backend.setOutput(m_working, maxSpeed);
            EXPECT_EQ(m_backend.start(), StartResult::NO_OUTPUT) << maxSpeed;
        }

        m_backend.setOutput(m_working, MAX_SPEED);
        EXPECT_EQ(m_backend.start(), StartResult::OK);
    }

    TEST_F(SimEscFailureTest, ACommandThatDoesNotLeaveKeepsTheHoldOfTheOneBefore)
    {
        m_backend.setOutput(m_working, MAX_SPEED);
        ASSERT_EQ(m_backend.start(), StartResult::OK);
        ASSERT_EQ(m_backend.send(COMMANDS), SendResult::OK);

        m_backend.setOutput(m_broken, MAX_SPEED);
        m_logical.advance(esc::COMMAND_HOLD - 1ms);
        EXPECT_EQ(m_backend.send(COMMANDS), SendResult::FAILED);
        m_logical.advance(1ms);

        EXPECT_EQ(m_backend.silences(), 1U);
    }

    TEST_F(SimEscFailureTest, StopsThatDoNotLeaveAreToldByTheNextSend)
    {
        m_backend.setOutput(m_working, MAX_SPEED);
        ASSERT_EQ(m_backend.start(), StartResult::OK);
        ASSERT_EQ(m_backend.send(COMMANDS), SendResult::OK);

        m_backend.setOutput(m_broken, MAX_SPEED);
        m_logical.advance(esc::COMMAND_HOLD);
        m_backend.setOutput(m_working, MAX_SPEED);

        EXPECT_EQ(m_backend.send(COMMANDS), SendResult::FAILED);
        EXPECT_EQ(m_backend.send(COMMANDS), SendResult::OK);
    }

    TEST(SimMotorsOfTest, TheTopicHoldsTheNameOfTheDrone)
    {
        const SimMotors motors = simMotorsOf("quad");

        EXPECT_EQ(motors.topic, "/quad/command/motor_speed");
        EXPECT_EQ(motors.maxSpeed, 2800.0);
    }

} // namespace
} // namespace quadrille::sim
