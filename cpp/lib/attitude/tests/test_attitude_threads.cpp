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

    /** @brief The longest wait for READY, on a loaded machine: longer, the loop does not run */
    constexpr std::chrono::seconds LONGEST_START{30};

    /** @brief The rate around Z of the sample of a time: its sign says if the time, in
     *         milliseconds, is even */
    float rateAt(act::os::Clock::time_point time)
    {
        const auto count =
            std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count();
        return count % 2 == 0 ? RATE : -RATE;
    }

    /** @brief A listener that checks each attitude told, in the thread of the object; only
     *         isReady is read by another thread while it runs */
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
            if (data.time <= m_lastTime)
            {
                ++notLater;
            }
            m_lastTime = data.time;
            // The offset learnt, taken off the rate, is too small to change its sign.
            if (!data.angularRate.has_value() || data.angularRate->z * rateAt(data.time) <= 0.0F)
            {
                ++torn;
            }
            isReady.store(true);
        }

        std::atomic<bool> isReady{false}; ///< Whether READY was told
        std::uint32_t ready{0};           ///< The READY ones told
        std::uint32_t notLater{0};        ///< Those not later than the one before
        std::uint32_t torn{0};            ///< Those whose rate is not that of their time

      private:
        act::os::Clock::time_point m_lastTime;
    };

    TEST(AttitudeThreads, NoSampleIsTornNorLostUncounted)
    {
        // Never moved: the backup does not fire.
        act::timer::ManualTimerManager clock;
        diag::CaptureLogSink sink;
        diag::DiagManager diag{{.system = clock, .logical = clock}, sink};
        CheckingListener listener;
        act::ao::ActiveObject<AttitudeEvent, AttitudeManager::QUEUE_CAPACITY> events;
        AttitudeManager manager{{.system = clock, .logical = clock}, diag, events, listener};
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(manager.init());
        events.start(manager);

        // This thread is that of imu.
        MadeUpImu imu;
        std::uint32_t samples = 0;
        const auto tellSample = [&] {
            const float rate = rateAt(imu.time + MadeUpImu::PERIOD);
            manager.onImuData(imu.sample({.x = 0.0F, .y = 0.0F, .z = rate}, LEVEL_UP));
            ++samples;
            if (samples % COMPASS_EVERY == 0)
            {
                manager.onCompassData(imu.compass(imu::CompassState::MEASURING, LEVEL_FIELD));
            }
        };
        manager.onImuData(imu.change(imu::ImuState::MEASURING));
        // The start needs START_SAMPLES samples taken: a loaded machine could write them all over.
        const auto deadline = std::chrono::steady_clock::now() + LONGEST_START;
        while (!listener.isReady.load() && std::chrono::steady_clock::now() < deadline)
        {
            tellSample();
            std::this_thread::yield();
        }
        EXPECT_TRUE(listener.isReady.load());
        for (std::uint32_t k = 0; k < SAMPLES; ++k)
        {
            tellSample();
        }
        // Handles what waits, then ends the thread: what the listener holds can be read.
        events.stop();

        EXPECT_EQ(listener.ready + AttitudeEstimator::START_SAMPLES - 1 +
                      manager.overwrittenSamples(),
                  samples);
        EXPECT_EQ(listener.notLater, 0U);
        EXPECT_EQ(listener.torn, 0U);
    }

} // namespace
} // namespace quadrille::attitude
