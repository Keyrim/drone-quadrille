#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"
#include "made_up_imu.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "null_esc_backend.hpp"
#include "recording_telemetry.hpp"

#include <gtest/gtest.h>

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stop_token>
#include <string_view>
#include <thread>
#include <vector>

namespace quadrille::attitude
{
namespace
{

    /** @brief The rate around Z of the samples, in rad/s: this one, or its opposite */
    constexpr float RATE = 0.5F;

    /** @brief The samples told without waiting, once READY */
    constexpr std::uint32_t SAMPLES = 20'000;

    /** @brief The bursts of samples whose last one is waited for, once READY */
    constexpr std::uint32_t BURSTS = 100'000;

    /** @brief The samples of a burst at most */
    constexpr std::uint32_t LONGEST_BURST = 8;

    /** @brief The longest wait for the loop, on a loaded machine: longer, it does not run */
    constexpr std::chrono::seconds LONGEST_WAIT{30};

    /** @brief The rate around Z of the sample of a time: its sign says if the time, in
     *         milliseconds, is even */
    float rateAt(act::os::Clock::time_point time)
    {
        const auto count =
            std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count();
        return count % 2 == 0 ? RATE : -RATE;
    }

    /** @brief The groups of attitude, and the value of a count of each */
    constexpr std::string_view ANGLES = "attitude.angles";
    constexpr float ANGLE_SCALE = 0.01F;
    constexpr std::string_view RATES = "attitude.rate";
    constexpr float RATE_SCALE = 0.0011F;
    constexpr std::string_view SETPOINTS = "attitude.setpoint";

    /** @brief The setpoints given in turn, whose four values tell each which one it is */
    constexpr std::uint32_t SETPOINT_KINDS = 10;

    /** @brief The rate around each axis of a setpoint, in rad/s, for a throttle of 1 */
    constexpr float RATE_OF_FULL_THROTTLE = 10.0F;

    /** @brief The setpoint of a number: its throttle, never zero, and a rate around each axis that
     *         goes with it */
    RateSetpoint setpointOf(std::uint32_t number)
    {
        const float throttle =
            static_cast<float>(1 + (number % SETPOINT_KINDS)) / static_cast<float>(SETPOINT_KINDS);
        const float rate = throttle * RATE_OF_FULL_THROTTLE;
        return {.rate = {.x = rate, .y = rate, .z = rate}, .throttle = throttle};
    }

    /** @brief Whether the four values published are those of one setpoint, but for the rounding of
     *         the rate and that of the throttle */
    bool isOneSetpoint(const telemetry::PublishedSample &sample)
    {
        constexpr std::size_t VALUES = 4;
        constexpr float ROUNDING = 2.0F * RATE_SCALE;
        if (sample.values.size() != VALUES)
        {
            return false;
        }
        const float rate = sample.values[3] * RATE_OF_FULL_THROTTLE;
        return std::abs(sample.values[0] - rate) <= ROUNDING &&
               std::abs(sample.values[1] - rate) <= ROUNDING &&
               std::abs(sample.values[2] - rate) <= ROUNDING;
    }

    /** @brief Whether the values of an attitude belong together: a READY one has the rate of its
     *         time, another has none */
    bool isWhole(const AttitudeData &data)
    {
        const bool isReady = data.state == AttitudeState::READY;
        if (data.angularRate.has_value() != isReady || data.orientation.has_value() != isReady)
        {
            return false;
        }
        // The offset learnt, taken off the rate, is too small to change its sign.
        return !isReady || data.angularRate->z * rateAt(data.time) > 0.0F;
    }

    /** @brief Whether a sample published is that of an attitude: its time, and its values within
     *         one count */
    bool isSampleOf(const telemetry::PublishedSample &sample,
                    act::os::Clock::time_point time,
                    const std::array<float, 3> &values,
                    float scale)
    {
        if (sample.time != time || sample.values.size() != values.size())
        {
            return false;
        }
        for (std::size_t i = 0; i < values.size(); ++i)
        {
            if (std::abs(sample.values[i] - values.at(i)) > scale)
            {
                return false;
            }
        }
        return true;
    }

    /** @brief A listener that checks each attitude told, in the thread of the object; only
     *         lastTime is read by another thread while it runs */
    class CheckingListener final : public AbsAttitudeListener
    {
      public:
        void onAttitude(const AttitudeData &data) override
        {
            if (data.state != AttitudeState::READY)
            {
                return;
            }
            ++ready;
            if (keepsReady)
            {
                kept.push_back(data);
            }
            if (data.time <= lastTime.load())
            {
                ++notLater;
            }
            if (!isWhole(data))
            {
                ++torn;
            }
            lastTime.store(data.time);
        }

        /** @brief The time of the last READY one told; zero before the first */
        std::atomic<act::os::Clock::time_point> lastTime;
        std::uint32_t ready{0};         ///< The READY ones told
        std::uint32_t notLater{0};      ///< Those not later than the one before
        std::uint32_t torn{0};          ///< Those whose rate is not that of their time
        bool keepsReady{false};         ///< Whether they are kept; set before the thread starts
        std::vector<AttitudeData> kept; ///< The READY ones told, in order, when they are kept
    };

    /** @brief The attitude in the thread of its object; that of the test is that of imu */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeThreadsTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_esc.init());
            ASSERT_TRUE(m_motor.init());
            ASSERT_TRUE(m_manager.init());
        }

        /** @brief Start the thread, then tell samples until the attitude is READY
         *  @return Whether it is, within LONGEST_WAIT */
        [[nodiscard]] bool start()
        {
            m_events.start(m_manager);
            m_manager.onImuData(m_imu.change(imu::ImuState::MEASURING));
            // The start needs START_SAMPLES samples taken: a loaded machine could write them all
            // over.
            const auto deadline = std::chrono::steady_clock::now() + LONGEST_WAIT;
            while (!isReady() && std::chrono::steady_clock::now() < deadline)
            {
                tellSample();
                std::this_thread::yield();
            }
            return isReady();
        }

        void TearDown() override
        {
            // Before the manager, its handler, is destroyed.
            m_events.stop();
        }

        /** @brief imu tells a sample, and a field every COMPASS_EVERY */
        void tellSample()
        {
            const float rate = rateAt(m_imu.time + MadeUpImu::PERIOD);
            m_manager.onImuData(m_imu.sample({.x = 0.0F, .y = 0.0F, .z = rate}, LEVEL_UP));
            ++m_samples;
            if (m_samples % COMPASS_EVERY == 0)
            {
                m_manager.onCompassData(m_imu.compass(imu::CompassState::MEASURING, LEVEL_FIELD));
            }
        }

        /** @brief Whether a READY attitude was told */
        [[nodiscard]] bool isReady() const
        {
            return m_listener.lastTime.load() != act::os::Clock::time_point{};
        }

        /** @brief Wait until the attitude of the last sample is told
         *  @return Whether it was, within LONGEST_WAIT */
        [[nodiscard]] bool waitForLastSample() const
        {
            const auto deadline = std::chrono::steady_clock::now() + LONGEST_WAIT;
            while (m_listener.lastTime.load() != m_imu.time)
            {
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    return false;
                }
                std::this_thread::yield();
            }
            return true;
        }

        act::timer::ManualTimerManager m_clock; ///< Never moved: the backup does not fire
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_clock, .logical = m_clock}, m_sink};
        CheckingListener m_listener;
        act::ao::ActiveObject<AttitudeEvent, AttitudeManager::QUEUE_CAPACITY> m_events;
        telemetry::RecordingTelemetry m_telemetry{m_diag};
        esc::NullEscBackend m_backend;
        esc::EscManager m_esc{m_diag, m_backend};
        motor::MotorManager m_motor{m_diag, m_esc, motor::MotorConfig{}};
        ComplementaryFilter m_filter;
        AttitudeManager m_manager{{.system = m_clock, .logical = m_clock},
                                  m_diag,
                                  m_telemetry.root(),
                                  m_motor,
                                  m_filter,
                                  m_events,
                                  m_listener};
        MadeUpImu m_imu;
        std::uint32_t m_samples{0}; ///< The samples told
    };

    TEST_F(AttitudeThreadsTest, NoSampleIsTornNorLostUncounted)
    {
        // Before the thread starts, so that each attitude it tells is published. What it publishes
        // is written under the lock of the tree, and read here once the thread has ended.
        m_telemetry.turnOn();
        m_listener.keepsReady = true;
        ASSERT_TRUE(start());
        for (std::uint32_t k = 0; k < SAMPLES; ++k)
        {
            tellSample();
        }
        // Handles what waits, then ends the thread: what the listener and the sink hold can be
        // read.
        m_events.stop();

        EXPECT_EQ(m_listener.ready + AttitudeEstimator::START_SAMPLES - 1 +
                      m_manager.overwrittenSamples(),
                  m_samples);
        EXPECT_EQ(m_listener.notLater, 0U);
        EXPECT_EQ(m_listener.torn, 0U);

        // Published as told, each once, in order.
        const std::vector<telemetry::PublishedSample> angles = m_telemetry.samplesOf(ANGLES);
        const std::vector<telemetry::PublishedSample> rates = m_telemetry.samplesOf(RATES);
        ASSERT_EQ(m_listener.kept.size(), m_listener.ready);
        ASSERT_EQ(angles.size(), m_listener.kept.size());
        ASSERT_EQ(rates.size(), m_listener.kept.size());
        std::uint32_t otherThanTold = 0;
        for (std::size_t i = 0; i < m_listener.kept.size(); ++i)
        {
            const AttitudeData &told = m_listener.kept[i];
            const Angles angle = anglesOf(told.orientation.value_or(Quaternion{}));
            const imu::Vector3 rate = told.angularRate.value_or(imu::Vector3{});
            if (!isSampleOf(angles[i],
                            told.time,
                            {angle.roll, angle.pitch, angle.heading},
                            ANGLE_SCALE) ||
                !isSampleOf(rates[i], told.time, {rate.x, rate.y, rate.z}, RATE_SCALE))
            {
                ++otherThanTold;
            }
        }
        EXPECT_EQ(otherThanTold, 0U);
    }

    TEST_F(AttitudeThreadsTest, TheLastSampleOfABurstGetsItsTurn)
    {
        // The groups stay off: the samples are too many for a sink that keeps them all.
        ASSERT_TRUE(start());
        // It may come while a turn of the burst takes its wake-up and its deposits, where no test
        // can stop the loop: enough bursts end there. Without a turn of its own, it would wait for
        // the backup, which never fires here.
        for (std::uint32_t burst = 0; burst < BURSTS; ++burst)
        {
            for (std::uint32_t k = 0; k <= burst % LONGEST_BURST; ++k)
            {
                tellSample();
            }
            ASSERT_TRUE(waitForLastSample()) << "burst " << burst;
        }
    }

    TEST_F(AttitudeThreadsTest, NoSetpointNorLastAttitudeIsTorn)
    {
        m_telemetry.turnOn();
        ASSERT_TRUE(start());
        m_motor.release();
        // As flight, in a thread of its own: it gives setpoints and reads the attitude without a
        // pause, while the loop takes the former and writes the latter.
        std::atomic<bool> hasGiven{false};
        std::uint32_t torn = 0; // Of the thread, read once it is joined
        std::jthread flight([&](const std::stop_token &stop) {
            for (std::uint32_t number = 0; !stop.stop_requested(); ++number)
            {
                m_manager.setSetpoint(setpointOf(number));
                torn += isWhole(m_manager.lastAttitude()) ? 0U : 1U;
                hasGiven.store(true);
            }
        });
        while (!hasGiven.load())
        {
            std::this_thread::yield();
        }
        for (std::uint32_t k = 0; k < SAMPLES; ++k)
        {
            tellSample();
            // Each sample gets its turn, however loaded the machine is.
            ASSERT_TRUE(waitForLastSample()) << "sample " << k;
        }
        flight.request_stop();
        flight.join();
        m_events.stop();

        EXPECT_EQ(torn, 0U);
        std::uint32_t tornSetpoints = 0;
        std::uint32_t taken = 0;
        for (const telemetry::PublishedSample &sample : m_telemetry.samplesOf(SETPOINTS))
        {
            tornSetpoints += isOneSetpoint(sample) ? 0U : 1U;
            taken += sample.values.back() > 0.0F ? 1U : 0U;
        }
        EXPECT_EQ(tornSetpoints, 0U);
        EXPECT_GE(taken, SAMPLES);
    }

} // namespace
} // namespace quadrille::attitude
