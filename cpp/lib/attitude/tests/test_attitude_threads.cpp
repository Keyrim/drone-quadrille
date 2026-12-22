#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"
#include "made_up_imu.hpp"
#include "silent_telemetry.hpp"

#include <gtest/gtest.h>

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>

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
            if (data.time <= lastTime.load())
            {
                ++notLater;
            }
            // The offset learnt, taken off the rate, is too small to change its sign.
            if (!data.angularRate.has_value() || data.angularRate->z * rateAt(data.time) <= 0.0F)
            {
                ++torn;
            }
            lastTime.store(data.time);
        }

        /** @brief The time of the last READY one told; zero before the first */
        std::atomic<act::os::Clock::time_point> lastTime;
        std::uint32_t ready{0};    ///< The READY ones told
        std::uint32_t notLater{0}; ///< Those not later than the one before
        std::uint32_t torn{0};     ///< Those whose rate is not that of their time
    };

    /** @brief The attitude in the thread of its object; that of the test is that of imu */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeThreadsTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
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
            ASSERT_TRUE(isReady());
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
        telemetry::SilentTelemetry m_telemetry{m_diag};
        AttitudeManager m_manager{{.system = m_clock, .logical = m_clock},
                                  m_diag,
                                  m_telemetry.root(),
                                  m_events,
                                  m_listener};
        MadeUpImu m_imu;
        std::uint32_t m_samples{0}; ///< The samples told
    };

    TEST_F(AttitudeThreadsTest, NoSampleIsTornNorLostUncounted)
    {
        for (std::uint32_t k = 0; k < SAMPLES; ++k)
        {
            tellSample();
        }
        // Handles what waits, then ends the thread: what the listener holds can be read.
        m_events.stop();

        EXPECT_EQ(m_listener.ready + AttitudeEstimator::START_SAMPLES - 1 +
                      m_manager.overwrittenSamples(),
                  m_samples);
        EXPECT_EQ(m_listener.notLater, 0U);
        EXPECT_EQ(m_listener.torn, 0U);
    }

    TEST_F(AttitudeThreadsTest, TheLastSampleOfABurstGetsItsTurn)
    {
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

} // namespace
} // namespace quadrille::attitude
