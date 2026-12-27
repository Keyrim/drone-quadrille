#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/services/null_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "baro/constants/baro_timings.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/types/baro_event.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "drone_link_player.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/imu_event.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "null_esc_backend.hpp"
#include "recording_baro_listener.hpp"
#include "recording_imu_listener.hpp"
#include "silent_telemetry.hpp"
#include "sim/constants/sim_timings.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/types/link_state.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using Duration = act::os::Clock::duration;

    /** @brief What a queue of these tests holds */
    constexpr std::size_t CAPACITY = 8;

    /** @brief A time for a thread that would still empty the queues to do so */
    constexpr std::chrono::milliseconds QUIET{3 * IDLE_PERIOD};

    /** @brief The highest speed of a rotor in these tests, in rad/s */
    constexpr double MAX_SPEED = 800.0;

    // What a drone measures in a step, in the units of the link, which are those of the components.
    constexpr std::array<float, 3> RATE{0.5F, -0.25F, 0.125F};
    constexpr std::array<float, 3> ACCELERATION{1.0F, 2.0F, 9.8F};
    constexpr std::array<float, 3> FIELD{1.0F, 21.0F, -42.0F};
    constexpr float PRESSURE = 101'325.0F;

    /** @brief Wait for a condition, set in the thread of the steps, at most for a few seconds */
    bool waitUntil(const std::function<bool()> &condition)
    {
        const auto end = std::chrono::steady_clock::now() + 5s;
        while (!condition())
        {
            if (std::chrono::steady_clock::now() >= end)
            {
                return false;
            }
            std::this_thread::sleep_for(1ms);
        }
        return true;
    }

    /** @brief Expect a vector told to be the one given */
    void expectSame(const std::optional<imu::Vector3> &told, const std::array<float, 3> &given)
    {
        ASSERT_TRUE(told.has_value());
        const imu::Vector3 value = told.value_or(imu::Vector3{});
        EXPECT_EQ((std::array<float, 3>{value.x, value.y, value.z}), given);
    }

    /** @brief A handler that notes its name in a list shared with others, then does what a test
     *         asks */
    class NamedHandler final : public act::ao::AbsActiveObjectHandler<int>
    {
      public:
        NamedHandler(char name, std::string &order)
            : m_name(name),
              m_order(order)
        {
        }

        void handle(const int &msg) override
        {
            m_order.push_back(m_name);
            if (duringCall)
            {
                duringCall(msg);
            }
        }

        std::function<void(int)> duringCall; ///< What a test does in each call

      private:
        char m_name;
        std::string &m_order;
    };

    class SimStepsTest : public testing::Test
    {
      protected:
        void TearDown() override
        {
            // Before what the steps call is destroyed.
            m_sim.stop();
        }

        DroneLinkPlayer m_gazebo;
        SimManager m_sim{m_gazebo.config(MAX_SPEED)};
    };

    /** @brief Three queues, of the handlers a, b and c, given to the step in this order */
    class SimStepQueuesTest : public SimStepsTest
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
            m_aEvents.start(m_a);
            m_bEvents.start(m_b);
            m_cEvents.start(m_c);
        }

        /** @brief The handlers called so far, in order; once stop() returned, or in a step */
        std::string m_order;
        bool m_areAccepted{false}; ///< Whether the posts of a call were, read as m_order is
        NamedHandler m_a{'a', m_order};
        NamedHandler m_b{'b', m_order};
        NamedHandler m_c{'c', m_order};
        StepActiveObject<int, CAPACITY> m_aEvents;
        StepActiveObject<int, CAPACITY> m_bEvents;
        StepActiveObject<int, CAPACITY> m_cEvents;
    };

    TEST_F(SimStepQueuesTest, TheQueuesAreEmptiedInTheOrderGiven)
    {
        m_sim.startSteps({m_aEvents, m_bEvents, m_cEvents});
        {
            act::timer::Timer timer{m_sim.logicalTimers(), [this](act::timer::Timer::StartId) {
                                        // The opposite order.
                                        m_areAccepted = m_cEvents.postEvent(0) &&
                                                        m_bEvents.postEvent(0) &&
                                                        m_aEvents.postEvent(0);
                                    }};
            timer.startOnce(1ms);

            ASSERT_TRUE(m_gazebo.step(1ms).has_value());
            m_sim.stop();
        }
        EXPECT_TRUE(m_areAccepted);

        EXPECT_EQ(m_order, "abc");
    }

    TEST_F(SimStepQueuesTest, APostToAQueueAlreadyEmptiedIsHandledInTheSameStep)
    {
        m_c.duringCall = [this](int msg) {
            if (msg == 0)
            {
                m_areAccepted = m_cEvents.postEvent(1) && m_aEvents.postEvent(1);
            }
        };
        ASSERT_TRUE(m_cEvents.postEvent(0));
        m_sim.startSteps({m_aEvents, m_bEvents, m_cEvents});

        ASSERT_TRUE(m_gazebo.step(1ms).has_value());
        m_sim.stop();

        EXPECT_TRUE(m_areAccepted);
        EXPECT_EQ(m_order, "cca");
    }

    TEST_F(SimStepQueuesTest, APostOfAnotherThreadIsHandledWhilePaused)
    {
        // As a timer of the system clock: it does not wait for a frame, which a paused Gazebo does
        // not send.
        m_sim.startSteps({m_aEvents});
        std::atomic<bool> isHandled{false};
        m_a.duringCall = [&isHandled](int) { isHandled = true; };

        ASSERT_TRUE(m_aEvents.postEvent(0));

        EXPECT_TRUE(waitUntil([&isHandled] { return isHandled.load(); }));
        // The pause is no end of the link.
        EXPECT_EQ(m_sim.linkState(), LinkState::JOINED);
        EXPECT_TRUE(m_gazebo.step(1ms).has_value());
        m_sim.stop();
    }

    TEST_F(SimStepQueuesTest, NoQueueIsEmptiedAfterStop)
    {
        m_sim.startSteps({m_aEvents});
        m_sim.stop();
        ASSERT_TRUE(m_aEvents.postEvent(0));

        EXPECT_FALSE(m_gazebo.step(1ms).has_value());
        std::this_thread::sleep_for(QUIET);

        EXPECT_EQ(m_order, "");
    }

    TEST_F(SimStepQueuesTest, StopWaitsForTheStepThatRuns)
    {
        std::atomic<bool> isRunning{false};
        std::atomic<bool> isDone{false};
        m_a.duringCall = [&isRunning, &isDone](int) {
            isRunning = true;
            std::this_thread::sleep_for(100ms);
            isDone = true;
        };
        m_sim.startSteps({m_aEvents});
        {
            // Posted in the step: before the frame, the queue is emptied without a step.
            act::timer::Timer timer{m_sim.logicalTimers(), [this](act::timer::Timer::StartId) {
                                        m_areAccepted = m_aEvents.postEvent(0);
                                    }};
            timer.startOnce(1ms);
            m_gazebo.send(1ms);
            EXPECT_TRUE(waitUntil([&isRunning] { return isRunning.load(); }));

            m_sim.stop();
        }
        EXPECT_TRUE(m_areAccepted);

        EXPECT_TRUE(isDone);
        // It is answered all the same.
        EXPECT_TRUE(m_gazebo.answer().has_value());
    }

    /** @brief The listener of imu: keeps every data, passes it on to the attitude, then posts to
     *         the queue of the control loop at each sample */
    class PassingListener final : public imu::AbsImuListener
    {
      public:
        PassingListener(attitude::AttitudeManager &attitude, act::ao::AbsActiveObject<int> &loop)
            : m_attitude(attitude),
              m_loop(loop)
        {
        }

        void onImuData(const imu::ImuData &data) override
        {
            kept.onImuData(data);
            m_attitude.onImuData(data);
            if (data.measures.angularRate.has_value())
            {
                EXPECT_TRUE(m_loop.postEvent(0));
            }
        }

        void onCompassData(const imu::CompassData &data) override
        {
            kept.onCompassData(data);
            m_attitude.onCompassData(data);
        }

        imu::RecordingImuListener kept; ///< Every data; read once the step is answered

      private:
        attitude::AttitudeManager &m_attitude;
        act::ao::AbsActiveObject<int> &m_loop;
    };

    /** @brief imu, baro, attitude and a control loop as a program puts them together, fed by the
     *         frames */
    class SimSensorsTest : public SimStepsTest
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_gazebo.join(m_sim, 0ms));
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init() && m_motor.init());
            ASSERT_TRUE(m_attitude.init());
            ASSERT_TRUE(m_baro.init());
            ASSERT_TRUE(m_imu.init());
            m_imuEvents.start(m_imu);
            m_baroEvents.start(m_baro);
            m_attitudeEvents.start(m_attitude);
            m_loopEvents.start(m_loop);
        }

        void startSteps()
        {
            m_sim.startSteps({m_imuEvents, m_baroEvents, m_attitudeEvents, m_loopEvents});
        }

        /** @brief The times of the steps of each millisecond, both ends included */
        static std::vector<Duration> EachMs(Duration first, Duration last)
        {
            std::vector<Duration> times;
            for (Duration time = first; time <= last; time += 1ms)
            {
                times.push_back(time);
            }
            return times;
        }

        /** @brief Make a step at each time, at rest, in their order
         *  @return Whether each one was answered */
        bool stepAt(const std::vector<Duration> &times)
        {
            bool areAnswered = true;
            for (const Duration time : times)
            {
                areAnswered = m_gazebo.step(time).has_value() && areAnswered;
            }
            return areAnswered;
        }

        /** @brief Expect no sample to be lost, from the frames to the attitude */
        void expectNoneLost()
        {
            EXPECT_EQ(m_sim.missingSamples(), 0U);
            EXPECT_EQ(m_imu.missedSamples(), 0U);
            EXPECT_EQ(m_attitude.overwrittenSamples(), 0U);
            EXPECT_EQ(m_attitude.turnsWithoutSample(), 0U);
            EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);
        }

        /** @brief The samples told, in order; once the step is answered */
        [[nodiscard]] std::vector<imu::ImuData> samples() const
        {
            std::vector<imu::ImuData> samples;
            for (const imu::ImuData &data : m_imuListener.kept.data)
            {
                if (data.measures.angularRate.has_value())
                {
                    samples.push_back(data);
                }
            }
            return samples;
        }

        /** @brief Their times */
        [[nodiscard]] std::vector<Duration> sampleTimes() const
        {
            std::vector<Duration> times;
            for (const imu::ImuData &data : samples())
            {
                times.push_back(data.time.time_since_epoch());
            }
            return times;
        }

        act::timer::ManualTimerManager m_system; ///< Never moved: no step is late
        diag::CaptureLogSink m_sink;
        time::Clocks m_clocks{.system = m_system, .logical = m_sim.logicalTimers()};
        diag::DiagManager m_diag{m_clocks, m_sink};
        telemetry::SilentTelemetry m_telemetry{m_diag};
        StepActiveObject<imu::ImuEvent, imu::ImuManager::QUEUE_CAPACITY> m_imuEvents;
        StepActiveObject<baro::BaroEvent, baro::BaroManager::QUEUE_CAPACITY> m_baroEvents;
        StepActiveObject<attitude::AttitudeEvent, attitude::AttitudeManager::QUEUE_CAPACITY>
            m_attitudeEvents;
        StepActiveObject<int, CAPACITY> m_loopEvents;
        std::string m_order; ///< Of the control loop: its name, once per sample
        NamedHandler m_loop{'l', m_order};
        // The motors stay cut, over an ESC that turns nothing.
        esc::NullEscBackend m_escBackend;
        esc::EscManager m_esc{m_diag, m_escBackend};
        motor::MotorManager m_motor{m_diag, m_esc, motor::MotorConfig{}};
        attitude::NullAttitudeListener m_attitudeListener;
        attitude::ComplementaryFilter m_filter;
        attitude::AttitudeManager m_attitude{m_clocks,
                                             m_diag,
                                             m_telemetry.root(),
                                             m_motor,
                                             m_filter,
                                             m_attitudeEvents,
                                             m_attitudeListener};
        baro::RecordingBaroListener m_baroListener;
        baro::BaroManager m_baro{m_clocks,
                                 m_diag,
                                 m_telemetry.root(),
                                 m_baroEvents,
                                 m_sim.baroBackend(),
                                 m_baroListener};
        PassingListener m_imuListener{m_attitude, m_loopEvents};
        imu::ImuManager m_imu{m_clocks,
                              m_diag,
                              m_telemetry.root(),
                              m_imuEvents,
                              m_sim.imuBackend(),
                              m_imuListener,
                              imu::ImuConfig{}};
    };

    TEST_F(SimSensorsTest, NoSampleIsMissingWhenTheDroneIsSlow)
    {
        const std::vector<Duration> times = EachMs(1ms, 50ms);
        m_loop.duringCall = [](int) { std::this_thread::sleep_for(3ms); };
        startSteps();

        ASSERT_TRUE(stepAt(times));

        EXPECT_EQ(sampleTimes(), times);
        expectNoneLost();
    }

    TEST_F(SimSensorsTest, TheAnswerComesOnceTheQueuesAreEmpty)
    {
        ASSERT_EQ(m_sim.escBackend().start(), esc::AbsEscBackend::StartResult::OK);
        // Another command at each step.
        constexpr int STEPS = 4;
        m_loop.duringCall = [this, command = 0.0F](int) mutable {
            command += 1.0F / STEPS;
            EXPECT_EQ(m_sim.escBackend().send({command, command, command, command}),
                      esc::AbsEscBackend::SendResult::OK);
        };
        startSteps();

        for (int k = 1; k <= STEPS; ++k)
        {
            const StepAnswer answer = m_gazebo.step(k * 1ms).value_or(StepAnswer{});
            EXPECT_TRUE(answer.hasSpeeds) << k;
            EXPECT_EQ(answer.speeds.front(), k * MAX_SPEED / STEPS);
        }
    }

    TEST_F(SimSensorsTest, TheMeasuresAreInTheUnitsOfTheComponents)
    {
        startSteps();

        ASSERT_TRUE(m_gazebo
                        .step(1ms,
                              {.hasField = true,
                               .hasPressure = true,
                               .angularRate = RATE,
                               .acceleration = ACCELERATION,
                               .field = FIELD,
                               .pressure = PRESSURE})
                        .has_value());
        // baro starts at the first step, at 1 ms, and reads a period later.
        ASSERT_TRUE(stepAt(EachMs(2ms, 1ms + baro::READ_PERIOD)));

        ASSERT_FALSE(samples().empty());
        const imu::ImuMeasures measures = samples().front().measures;
        expectSame(measures.angularRate, RATE);
        expectSame(measures.acceleration, ACCELERATION);
        // The frames after hold neither a field nor a pressure: theirs are not taken.
        ASSERT_EQ(m_imuListener.kept.compass.size(), 1U);
        expectSame(m_imuListener.kept.compass.front().magneticField, FIELD);
        ASSERT_FALSE(m_baroListener.data.empty());
        EXPECT_EQ(m_baroListener.data.back().measures.pressure, PRESSURE);
    }

    TEST_F(SimSensorsTest, AGapOfTheSamplesIsCounted)
    {
        startSteps();

        ASSERT_TRUE(stepAt({1ms, 2ms, 5ms, 6ms}));

        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{1ms, 2ms, 5ms, 6ms}));
        EXPECT_EQ(m_sim.missingSamples(), 2U);
    }

    TEST_F(SimSensorsTest, ASampleThatGoesBackIsDropped)
    {
        startSteps();

        ASSERT_TRUE(stepAt({5ms, 1ms, 2ms, 6ms}));

        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{5ms, 6ms}));
        EXPECT_EQ(m_sim.missingSamples(), 0U);
    }

    TEST_F(SimSensorsTest, NoMeasureIsGivenBeforeTheSteps)
    {
        ASSERT_TRUE(stepAt({1ms, 4ms}));
        startSteps();

        ASSERT_TRUE(stepAt({9ms}));

        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{9ms}));
        EXPECT_EQ(m_sim.missingSamples(), 0U);
    }

    TEST_F(SimSensorsTest, NoMeasureIsGivenAfterStop)
    {
        startSteps();
        ASSERT_TRUE(stepAt({1ms}));

        m_sim.stop();

        EXPECT_FALSE(m_gazebo.step(2ms).has_value());
        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{1ms}));
    }

} // namespace
} // namespace quadrille::sim
