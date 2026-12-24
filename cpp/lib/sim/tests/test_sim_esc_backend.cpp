#include "sim/services/sim_esc_backend.hpp"

#include "drone_link_player.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "sim/constants/step_link.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object_handler.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <future>
#include <limits>
#include <optional>
#include <thread>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using esc::EscCommands;
    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using Duration = act::os::Clock::duration;
    using Speeds = std::array<double, ROTORS>;
    using StartResult = esc::AbsEscBackend::StartResult;
    using SendResult = esc::AbsEscBackend::SendResult;

    constexpr double MAX_SPEED = 800.0; ///< The highest speed of the tests, in rad/s

    /** @brief The time of Gazebo when the drone starts: far from zero, as in a simulation that runs
     */
    constexpr Duration START = 5s;

    constexpr EscCommands COMMANDS{0.0F, 0.25F, 0.5F, 1.0F}; ///< One command per motor
    constexpr Speeds SPEEDS{0.0, 200.0, 400.0, 800.0};       ///< The same, times MAX_SPEED
    constexpr Speeds STOPS{0.0, 0.0, 0.0, 0.0};              ///< The four motors stopped

    /** @brief The commands that wait for a step, at most */
    constexpr std::size_t CAPACITY = 8;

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
        void SetUp() override
        {
            ASSERT_TRUE(m_gazebo.join(m_sim, START));
            m_events.start(m_loop);
            m_sim.startSteps({m_events});
        }

        void TearDown() override
        {
            // Before what the steps call is destroyed.
            m_sim.stop();
        }

        /** @brief Make the step at a time after START
         *  @return The speeds of its answer; none when it holds no command */
        std::optional<Speeds> stepAt(Duration time)
        {
            const std::optional<StepAnswer> answered = m_gazebo.step(START + time);
            EXPECT_TRUE(answered.has_value()) << "no answer";
            const StepAnswer answer = answered.value_or(StepAnswer{});
            return answer.hasSpeeds ? std::optional{answer.speeds} : std::nullopt;
        }

        /** @brief Send COMMANDS in the step at a time after START
         *  @return The speeds of its answer, as stepAt() */
        std::optional<Speeds> sendAt(Duration time)
        {
            EXPECT_TRUE(m_events.postEvent(COMMANDS));
            return stepAt(time);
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

        DroneLinkPlayer m_gazebo;
        SimManager m_sim{m_gazebo.config(MAX_SPEED)};
        SendingLoop m_loop{m_sim.escBackend()};
        StepActiveObject<EscCommands, CAPACITY> m_events;
    };

    TEST_F(SimEscBackendTest, SendsTheSpeeds)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        EXPECT_EQ(stepAt(1ms), std::nullopt);

        EXPECT_EQ(sendAt(2ms), SPEEDS);

        EXPECT_EQ(m_loop.results, (std::vector<SendResult>{SendResult::OK}));
    }

    TEST_F(SimEscBackendTest, ACommandLeavesOnce)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_EQ(sendAt(1ms), SPEEDS);

        EXPECT_EQ(stepAt(2ms), std::nullopt);
    }

    TEST_F(SimEscBackendTest, ACommandGivenBetweenTwoStepsLeavesWithTheNextAnswer)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_EQ(stepAt(1ms), std::nullopt);

        // Handled while no frame comes, as when Gazebo is paused.
        ASSERT_TRUE(m_events.postEvent(COMMANDS));
        ASSERT_TRUE(waitUntilSent(1));

        EXPECT_EQ(stepAt(2ms), SPEEDS);
    }

    TEST_F(SimEscBackendTest, StopsAfterTheHold)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_EQ(sendAt(0ms), SPEEDS);

        EXPECT_EQ(stepAt(29ms), std::nullopt);
        EXPECT_EQ(backend().silences(), 0U);

        EXPECT_EQ(stepAt(31ms), STOPS);
        EXPECT_EQ(backend().silences(), 1U);

        EXPECT_EQ(stepAt(60ms), std::nullopt);
        EXPECT_EQ(backend().silences(), 1U);
    }

    TEST_F(SimEscBackendTest, TheEndOfTheHoldAnswersFourStops)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_TRUE(m_events.postEvent(COMMANDS));
        ASSERT_TRUE(waitUntilSent(1));

        // The hold of a command that has not left ends in the way: it is too old to leave.
        EXPECT_EQ(stepAt(40ms), STOPS);
    }

    TEST_F(SimEscBackendTest, ACommandStartsItAgain)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);

        constexpr int TIMES = 10;
        for (int k = 1; k <= TIMES; ++k)
        {
            EXPECT_EQ(sendAt(k * 20ms), SPEEDS) << k;
        }

        EXPECT_EQ(backend().silences(), 0U);
    }

    TEST_F(SimEscBackendTest, NothingWhilePaused)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        ASSERT_EQ(sendAt(0ms), SPEEDS);

        // A paused Gazebo sends no frame, here for longer than the hold in real time.
        std::this_thread::sleep_for(100ms);

        EXPECT_EQ(backend().silences(), 0U);
        EXPECT_EQ(stepAt(1ms), std::nullopt);
    }

    TEST_F(SimEscBackendTest, NothingTurnsAfterAStopAmongTheCommands)
    {
        // The program stops while the loop sends, each millisecond of a Gazebo that runs fast.
        ASSERT_EQ(backend().start(), StartResult::OK);
        act::timer::Timer loop{m_sim.logicalTimers(), [this](act::timer::Timer::StartId) {
                                   static_cast<void>(m_events.postEvent(COMMANDS));
                               }};
        loop.startPeriodic(1ms);
        std::future<void> gazebo = std::async(std::launch::async, [this] {
            Duration time = START;
            while (m_gazebo.step(time).has_value())
            {
                time += 1ms;
            }
        });
        EXPECT_TRUE(waitUntilSent(10));

        m_sim.stop();

        const std::size_t sent = m_loop.sent;
        gazebo.get();
        // The link has ended, which stops the rotors; no command came after.
        EXPECT_FALSE(m_gazebo.hasDrone());
        EXPECT_EQ(m_loop.sent, sent);
    }

    TEST_F(SimEscBackendTest, ACommandAfterTheStopIsRefused)
    {
        ASSERT_EQ(backend().start(), StartResult::OK);
        m_sim.stop();

        // From the thread of the test: no step runs any more.
        EXPECT_EQ(backend().send(COMMANDS), SendResult::FAILED);
    }

    TEST_F(SimEscBackendTest, NothingIsSentBeforeTheStart)
    {
        EXPECT_EQ(sendAt(0ms), std::nullopt);

        EXPECT_EQ(m_loop.results, (std::vector<SendResult>{SendResult::FAILED}));
    }

    /** @brief The backend alone, in the thread of the test */
    TEST(SimEscFailureTest, StartNeedsAHighestSpeed)
    {
        act::timer::ManualTimerManager logical;
        SimEscBackend backend{logical};
        EXPECT_EQ(backend.start(), StartResult::NO_OUTPUT);
        for (const double maxSpeed : {0.0,
                                      -MAX_SPEED,
                                      std::numeric_limits<double>::infinity(),
                                      std::numeric_limits<double>::quiet_NaN()})
        {
            backend.setMaxSpeed(maxSpeed);
            EXPECT_EQ(backend.start(), StartResult::NO_OUTPUT) << maxSpeed;
        }

        backend.setMaxSpeed(MAX_SPEED);
        EXPECT_EQ(backend.start(), StartResult::OK);
        EXPECT_EQ(backend.start(), StartResult::BUSY);
    }

} // namespace
} // namespace quadrille::sim
