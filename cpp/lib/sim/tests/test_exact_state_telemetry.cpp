#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "drone_link_player.hpp"
#include "recording_telemetry.hpp"
#include "sim/models/exact_state.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/types/link_state.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;

    /** @brief A quarter turn around X, the nose to the east, with other values on each axis */
    constexpr ExactState STATE{.orientation = {0.70711F, 0.70711F, 0.0F, 0.0F},
                               .angularRate = {1.1F, -2.2F, 3.3F},
                               .position = {1.0F, -2.0F, 3.0F},
                               .velocity = {-4.0F, 5.0F, -6.0F}};
    /** @brief The roll, the pitch and the heading of STATE, in degrees */
    constexpr std::array<float, 3> ANGLES{90.0F, 0.0F, 90.0F};

    // How far a value may be once turned into counts and back, in the unit of its group.
    constexpr float ANGLE_TOLERANCE = 0.02F;
    constexpr float RATE_TOLERANCE = 0.001F;
    constexpr float POSITION_TOLERANCE = 0.006F;
    constexpr float VELOCITY_TOLERANCE = 0.006F;

    /** @brief Expect the values of a sample, each within a tolerance */
    void expectNear(const std::vector<float> &values,
                    const std::array<float, 3> &expected,
                    float tolerance)
    {
        ASSERT_EQ(values.size(), expected.size());
        for (std::size_t channel = 0; channel < expected.size(); ++channel)
        {
            EXPECT_NEAR(values.at(channel), expected.at(channel), tolerance) << channel;
        }
    }

    /** @brief A manager and a telemetry in the order of a program: the tree of the telemetry goes
     *         before the manager */
    class ExactStateTelemetryTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        void TearDown() override
        {
            m_sim.stop();
        }

        /** @brief Join Gazebo at a time, give the manager the telemetry, and start the steps */
        void start(std::chrono::nanoseconds time)
        {
            ASSERT_TRUE(m_gazebo.join(m_sim, time));
            m_sim.startTelemetry(m_telemetry.root());
            m_sim.startSteps({});
            m_telemetry.turnOn();
        }

        DroneLinkPlayer m_gazebo;
        SimManager m_sim{m_gazebo.config()};
        act::timer::ManualTimerManager m_system;
        diag::CaptureLogSink m_sink;
        time::Clocks m_clocks{.system = m_system, .logical = m_sim.logicalTimers()};
        diag::DiagManager m_diag{m_clocks, m_sink};
        telemetry::RecordingTelemetry m_telemetry{m_diag};
    };

    TEST_F(ExactStateTelemetryTest, EachStepPublishesTheFourGroups)
    {
        start(5ms);
        StepFrame frame = DroneLinkPlayer::AtRest();
        frame.exact = STATE;

        ASSERT_TRUE(m_gazebo.step(6ms, frame).has_value());
        ASSERT_TRUE(m_gazebo.step(7ms, frame).has_value());

        const auto angles = m_telemetry.samplesOf("sim.angles");
        const auto rates = m_telemetry.samplesOf("sim.rate");
        const auto positions = m_telemetry.samplesOf("sim.position");
        const auto velocities = m_telemetry.samplesOf("sim.velocity");
        ASSERT_EQ(angles.size(), 2U);
        ASSERT_EQ(rates.size(), 2U);
        ASSERT_EQ(positions.size(), 2U);
        ASSERT_EQ(velocities.size(), 2U);
        // The time of the sample of the IMU of the step.
        EXPECT_EQ(angles.at(0).time, act::os::Clock::time_point{6ms});
        EXPECT_EQ(angles.at(1).time, act::os::Clock::time_point{7ms});
        expectNear(angles.at(0).values, ANGLES, ANGLE_TOLERANCE);
        expectNear(rates.at(1).values, STATE.angularRate, RATE_TOLERANCE);
        expectNear(positions.at(1).values, STATE.position, POSITION_TOLERANCE);
        expectNear(velocities.at(1).values, STATE.velocity, VELOCITY_TOLERANCE);
    }

    TEST_F(ExactStateTelemetryTest, TheGroupsAreGoneOnceStopped)
    {
        start(5ms);
        ASSERT_NE(m_telemetry.group("sim.angles"), nullptr);

        m_sim.stop();

        // So the tree may go before the manager does.
        EXPECT_EQ(m_telemetry.group("sim.angles"), nullptr);
        EXPECT_EQ(m_telemetry.group("sim.rate"), nullptr);
        EXPECT_EQ(m_telemetry.group("sim.position"), nullptr);
        EXPECT_EQ(m_telemetry.group("sim.velocity"), nullptr);
    }

    TEST_F(ExactStateTelemetryTest, WithoutTelemetryTheStepsRunAllTheSame)
    {
        ASSERT_TRUE(m_gazebo.join(m_sim, 5ms));
        m_sim.startSteps({});
        m_telemetry.turnOn();

        EXPECT_TRUE(m_gazebo.step(6ms).has_value());
        EXPECT_TRUE(m_gazebo.step(7ms).has_value());

        EXPECT_EQ(m_sim.linkState(), LinkState::JOINED);
        EXPECT_EQ(m_telemetry.group("sim.angles"), nullptr);
    }

} // namespace
} // namespace quadrille::sim
