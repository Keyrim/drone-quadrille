#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/null_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "baro/constants/baro_timings.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/types/baro_event.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "esc/services/esc_manager.hpp"
#include "gazebo_player.hpp"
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
#include "sim/models/sensor_topics.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/utilities/sensor_topics_of.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <act_ao/abs_active_object_handler.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using Duration = GazeboPlayer::Duration;

    /** @brief What a queue of these tests holds */
    constexpr std::size_t CAPACITY = 8;

    /** @brief The messages published to see that none is taken */
    constexpr int IGNORED = 20;

    constexpr double PRESSURE = 101'325.0; ///< A pressure, in pascals
    constexpr double RATE = 0.5;           ///< A rate, in rad/s

    // A field, in tesla, and the same in microtesla.
    constexpr double FIELD_X = 1e-6;
    constexpr double FIELD_Y = 21e-6;
    constexpr double FIELD_Z = -42e-6;
    constexpr imu::Vector3 FIELD{.x = 1.0F, .y = 21.0F, .z = -42.0F};

    /** @brief Wait for a condition, set in the thread of gz-transport, at most for a few seconds */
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
        static void SetUpTestSuite()
        {
            // As in test_sim_manager.cpp: a partition of their own, before any thread of
            // gz-transport.
            const std::string partition = "quadrille_test_" + std::to_string(::getpid());
            // NOLINTBEGIN(concurrency-mt-unsafe,misc-include-cleaner)
            ::setenv("GZ_PARTITION", partition.c_str(), 1);
            ::setenv("GZ_IP", "127.0.0.1", 1);
            // NOLINTEND(concurrency-mt-unsafe,misc-include-cleaner)
        }

        void TearDown() override
        {
            // Before what the steps call is destroyed.
            m_sim.stop();
        }

        /** @brief Start a manager while Gazebo publishes a time, as it does when it runs */
        bool initAt(SimManager &sim, Duration time)
        {
            std::atomic<bool> publishing{true};
            std::thread gazebo{[this, &publishing, time] {
                while (publishing)
                {
                    m_gazebo.clock(time);
                    std::this_thread::sleep_for(10ms);
                }
            }};
            const bool isStarted = sim.init();
            publishing = false;
            gazebo.join();
            return isStarted;
        }

        /** @brief Publish the clock at a time, and wait until every message so far is done */
        bool finishAt(SimManager &sim, Duration time)
        {
            m_gazebo.clock(time);
            return waitUntil(
                [&sim, time] { return sim.logicalTimers().now().time_since_epoch() >= time; });
        }

        GazeboPlayer m_gazebo;
        SimManager m_sim{
            {.clockTopic = GazeboPlayer::CLOCK_TOPIC, .sensors = GazeboPlayer::Sensors()}};
    };

    /** @brief Three queues, of the handlers a, b and c, given to the step in this order */
    class SimStepQueuesTest : public SimStepsTest
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(initAt(m_sim, 0ms));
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

            ASSERT_TRUE(finishAt(m_sim, 1ms));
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

        ASSERT_TRUE(finishAt(m_sim, 1ms));
        m_sim.stop();

        EXPECT_TRUE(m_areAccepted);
        EXPECT_EQ(m_order, "cca");
    }

    TEST_F(SimStepQueuesTest, APostOfAnotherThreadIsHandledWhilePaused)
    {
        // As a timer of the system clock: it does not wait for the time to move on.
        m_sim.startSteps({m_aEvents});
        std::atomic<bool> isHandled{false};
        m_a.duringCall = [&isHandled](int) { isHandled = true; };

        ASSERT_TRUE(m_aEvents.postEvent(0));

        EXPECT_TRUE(waitUntil([this, &isHandled] {
            m_gazebo.clock(0ms);
            return isHandled.load();
        }));
    }

    TEST_F(SimStepQueuesTest, NoQueueIsEmptiedAfterStop)
    {
        m_sim.startSteps({m_aEvents});
        m_sim.stop();
        ASSERT_TRUE(m_aEvents.postEvent(0));

        for (int k = 1; k <= IGNORED; ++k)
        {
            m_gazebo.clock(k * 1ms);
            m_gazebo.imu(k * 1ms);
            std::this_thread::sleep_for(5ms);
        }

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
        ASSERT_TRUE(m_aEvents.postEvent(0));
        m_sim.startSteps({m_aEvents});
        m_gazebo.clock(1ms);
        ASSERT_TRUE(waitUntil([&isRunning] { return isRunning.load(); }));

        m_sim.stop();

        EXPECT_TRUE(isDone);
    }

    /** @brief The listener of imu: keeps every data, and passes it on to the attitude */
    class PassingListener final : public imu::AbsImuListener
    {
      public:
        explicit PassingListener(attitude::AttitudeManager &attitude)
            : m_attitude(attitude)
        {
        }

        void onImuData(const imu::ImuData &data) override
        {
            kept.onImuData(data);
            m_attitude.onImuData(data);
            if (data.measures.angularRate.has_value())
            {
                samples.fetch_add(1);
            }
        }

        void onCompassData(const imu::CompassData &data) override
        {
            kept.onCompassData(data);
            m_attitude.onCompassData(data);
        }

        imu::RecordingImuListener kept;      ///< Every data; read once the steps are stopped
        std::atomic<std::size_t> samples{0}; ///< The samples with values, read at any time

      private:
        attitude::AttitudeManager &m_attitude;
    };

    /** @brief imu, baro and attitude as a program puts them together, fed by the topics */
    class SimSensorsTest : public SimStepsTest
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(initAt(m_sim, 0ms));
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init() && m_motor.init());
            ASSERT_TRUE(m_attitude.init());
            ASSERT_TRUE(m_baro.init());
            ASSERT_TRUE(m_imu.init());
            m_imuEvents.start(m_imu);
            m_baroEvents.start(m_baro);
            m_attitudeEvents.start(m_attitude);
        }

        void startSteps()
        {
            m_sim.startSteps({m_imuEvents, m_baroEvents, m_attitudeEvents});
        }

        /** @brief Publish the steps from 1 ms on, all at once, each its clock then its sample */
        void publishSamples(int count)
        {
            for (int k = 1; k <= count; ++k)
            {
                m_gazebo.clock(k * 1ms);
                m_gazebo.imu(k * 1ms);
            }
        }

        /** @brief Wait until a number of samples were told, then stop the steps */
        bool stopAfterSamples(std::size_t count)
        {
            const bool areTold =
                waitUntil([this, count] { return m_imuListener.samples.load() >= count; });
            m_sim.stop();
            return areTold;
        }

        /** @brief The samples told, in order; once the steps are stopped */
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
        // The motors stay cut, over an ESC that turns nothing.
        esc::NullEscBackend m_escBackend;
        esc::EscManager m_esc{m_diag, m_escBackend};
        motor::MotorManager m_motor{m_diag, m_esc, motor::MotorConfig{}};
        attitude::NullAttitudeListener m_attitudeListener;
        attitude::AttitudeManager m_attitude{
            m_clocks, m_diag, m_telemetry.root(), m_motor, m_attitudeEvents, m_attitudeListener};
        baro::RecordingBaroListener m_baroListener;
        baro::BaroManager m_baro{m_clocks,
                                 m_diag,
                                 m_telemetry.root(),
                                 m_baroEvents,
                                 m_sim.baroBackend(),
                                 m_baroListener};
        PassingListener m_imuListener{m_attitude};
        imu::ImuManager m_imu{m_clocks,
                              m_diag,
                              m_telemetry.root(),
                              m_imuEvents,
                              m_sim.imuBackend(),
                              m_imuListener,
                              imu::ImuConfig{}};
    };

    TEST_F(SimSensorsTest, ABurstOfSamplesIsWorkedThroughOneByOne)
    {
        // As after a stop of Gazebo of half a second: everything comes at once.
        constexpr int samples = 500;
        startSteps();
        m_gazebo.barometer(1ms, PRESSURE);

        publishSamples(samples);

        EXPECT_TRUE(stopAfterSamples(samples));
        EXPECT_EQ(sampleTimes().size(), static_cast<std::size_t>(samples));
        EXPECT_EQ(m_imu.missedSamples(), 0U);
        EXPECT_EQ(m_sim.missingSamples(), 0U);
        EXPECT_EQ(m_attitude.overwrittenSamples(), 0U);
        EXPECT_EQ(m_attitude.turnsWithoutSample(), 0U);
        EXPECT_EQ(m_sink.linesWith({"lost"}), 0U);
    }

    TEST_F(SimSensorsTest, TheTimeOfASampleIsItsStepWhicheverComesFirst)
    {
        startSteps();

        m_gazebo.clock(1ms);
        m_gazebo.imu(1ms);
        m_gazebo.imu(2ms);
        m_gazebo.clock(2ms);
        m_gazebo.clock(3ms);
        m_gazebo.imu(3ms);

        ASSERT_TRUE(stopAfterSamples(3));
        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{1ms, 2ms, 3ms}));
    }

    TEST_F(SimSensorsTest, TheMeasuresAreInTheUnitsOfTheComponents)
    {
        startSteps();

        m_gazebo.compass(1ms, FIELD_X, FIELD_Y, FIELD_Z);
        m_gazebo.barometer(1ms, PRESSURE);
        m_gazebo.imu(1ms, RATE);
        // baro starts at the first step, at 1 ms, and reads a period later.
        ASSERT_TRUE(finishAt(m_sim, 1ms + baro::READ_PERIOD));
        m_sim.stop();

        ASSERT_EQ(samples().size(), 1U);
        const imu::ImuMeasures measures = samples().front().measures;
        EXPECT_FLOAT_EQ(measures.angularRate.value_or(imu::Vector3{}).x, static_cast<float>(RATE));
        EXPECT_FLOAT_EQ(measures.acceleration.value_or(imu::Vector3{}).z,
                        static_cast<float>(GazeboPlayer::GRAVITY));
        ASSERT_EQ(m_imuListener.kept.compass.size(), 1U);
        const imu::Vector3 field =
            m_imuListener.kept.compass.front().magneticField.value_or(imu::Vector3{});
        EXPECT_FLOAT_EQ(field.x, FIELD.x);
        EXPECT_FLOAT_EQ(field.y, FIELD.y);
        EXPECT_FLOAT_EQ(field.z, FIELD.z);
        ASSERT_FALSE(m_baroListener.data.empty());
        EXPECT_FLOAT_EQ(m_baroListener.data.back().measures.pressure.value_or(0.0F),
                        static_cast<float>(PRESSURE));
    }

    TEST_F(SimSensorsTest, AGapOfTheSamplesIsCounted)
    {
        startSteps();

        m_gazebo.imu(1ms);
        m_gazebo.imu(2ms);
        m_gazebo.imu(5ms);
        m_gazebo.imu(6ms);

        ASSERT_TRUE(stopAfterSamples(4));
        EXPECT_EQ(m_sim.missingSamples(), 2U);
    }

    TEST_F(SimSensorsTest, ASampleThatGoesBackIsDropped)
    {
        // The world is reset: its time starts again.
        startSteps();

        m_gazebo.imu(5ms);
        m_gazebo.imu(1ms);
        m_gazebo.imu(2ms);
        m_gazebo.imu(6ms);

        ASSERT_TRUE(stopAfterSamples(2));
        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{5ms, 6ms}));
        EXPECT_EQ(m_sim.missingSamples(), 0U);
    }

    TEST_F(SimSensorsTest, NoMeasureIsGivenBeforeTheSteps)
    {
        m_gazebo.imu(1ms);
        m_gazebo.imu(4ms);
        ASSERT_TRUE(finishAt(m_sim, 4ms));
        startSteps();

        m_gazebo.imu(9ms);

        ASSERT_TRUE(stopAfterSamples(1));
        EXPECT_EQ(sampleTimes(), (std::vector<Duration>{9ms}));
        EXPECT_EQ(m_sim.missingSamples(), 0U);
    }

    TEST_F(SimSensorsTest, NoMeasureIsGivenAfterStop)
    {
        startSteps();
        m_gazebo.imu(1ms);
        ASSERT_TRUE(stopAfterSamples(1));

        for (int k = 2; k <= IGNORED; ++k)
        {
            m_gazebo.imu(k * 1ms);
            std::this_thread::sleep_for(5ms);
        }

        EXPECT_EQ(m_imuListener.samples.load(), 1U);
    }

    TEST_F(SimStepsTest, ASensorThatGivesNothingIsNamedAfterASecond)
    {
        ASSERT_TRUE(initAt(m_sim, 5s));
        m_gazebo.imu(5s + 1ms);
        m_gazebo.compass(5s + 1ms, FIELD_X, FIELD_Y, FIELD_Z);
        ASSERT_TRUE(finishAt(m_sim, 5s + SENSOR_SILENCE - 1ms));
        EXPECT_TRUE(m_sim.silentTopics().empty());

        ASSERT_TRUE(finishAt(m_sim, 5s + SENSOR_SILENCE));

        EXPECT_EQ(m_sim.silentTopics(),
                  (std::vector<std::string>{GazeboPlayer::Sensors().barometer}));
    }

    TEST_F(SimStepsTest, NoSensorIsSilentWhilePaused)
    {
        // A paused Gazebo sends its clock, at the same time, and no sensor.
        ASSERT_TRUE(initAt(m_sim, 5s));

        const auto end = std::chrono::steady_clock::now() + SENSOR_SILENCE + 200ms;
        while (std::chrono::steady_clock::now() < end)
        {
            m_gazebo.clock(5s);
            std::this_thread::sleep_for(20ms);
        }

        EXPECT_TRUE(m_sim.silentTopics().empty());
    }

    TEST_F(SimStepsTest, ASensorNotWantedIsNotSilent)
    {
        SimManager clockOnly{{.clockTopic = GazeboPlayer::CLOCK_TOPIC}};
        ASSERT_TRUE(initAt(clockOnly, 0s));

        ASSERT_TRUE(finishAt(clockOnly, 2 * SENSOR_SILENCE));

        EXPECT_TRUE(clockOnly.silentTopics().empty());
        clockOnly.stop();
    }

    TEST(SensorTopicsOfTest, TheTopicsHoldTheNamesOfTheWorldAndOfTheDrone)
    {
        const SensorTopics topics = sensorTopicsOf("flight", "quad");

        EXPECT_EQ(topics.imu, "/world/flight/model/quad/link/body/sensor/imu/imu");
        EXPECT_EQ(topics.compass, "/world/flight/model/quad/link/body/sensor/compass/magnetometer");
        EXPECT_EQ(topics.barometer,
                  "/world/flight/model/quad/link/body/sensor/barometer/air_pressure");
    }

} // namespace
} // namespace quadrille::sim
