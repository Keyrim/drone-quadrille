#include "attitude_estimation/models/angles.hpp"
#include "attitude_estimation/models/attitude_data.hpp"
#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/services/attitude_manager.hpp"
#include "attitude_estimation/types/attitude_state.hpp"
#include "attitude_estimation/types/heading_state.hpp"
#include "attitude_estimation/utilities/angles_of.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"
#include "recording_attitude_listener.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

namespace quadrille::attitude_estimation
{
namespace
{

    using imu::CompassState;
    using imu::ImuState;
    using imu::Vector3;

    constexpr float DEG = std::numbers::pi_v<float> / 180.0F;

    /** @brief The samples between two turns of the compass */
    constexpr std::uint32_t COMPASS_EVERY = 14;

    /** @brief What a drone at rest measures, its nose to the north, level */
    constexpr Vector3 LEVEL_UP{.x = 0.0F, .y = 0.0F, .z = 9.81F};
    constexpr Vector3 LEVEL_FIELD{.x = 21.0F, .y = 0.0F, .z = -43.0F};

    /** @brief The same, its right side down: its left side, Y, is up */
    constexpr Vector3 SIDE_UP{.x = 0.0F, .y = 9.81F, .z = 0.0F};
    constexpr Vector3 SIDE_FIELD{.x = 21.0F, .y = -43.0F, .z = 0.0F};

    /** @brief How far a heading is from another one, in degrees */
    float between(float a, float b)
    {
        constexpr float WHOLE_TURN = 360.0F;
        return std::fabs(std::remainder(a - b, WHOLE_TURN));
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeManagerTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
        }

        /** @brief A new state of the IMU */
        void imuIs(ImuState state)
        {
            m_time += std::chrono::milliseconds{1};
            m_imuState = state;
            m_manager.onImuData({.state = state, .time = m_time, .measures = {}});
        }

        /** @brief A sample, a millisecond after the last one */
        void sample(const Vector3 &rate, const Vector3 &acceleration)
        {
            m_time += std::chrono::milliseconds{1};
            m_manager.onImuData({.state = m_imuState,
                                 .time = m_time,
                                 .measures = {.angularRate = rate, .acceleration = acceleration}});
        }

        /** @brief A sample whose read failed */
        void emptySample()
        {
            m_time += std::chrono::milliseconds{1};
            m_manager.onImuData({.state = m_imuState, .time = m_time, .measures = {}});
        }

        /** @brief Samples whose rate, then whose acceleration, is not finite, or has a norm that
         *         is not */
        void notFiniteSamples()
        {
            using Limits = std::numeric_limits<float>;
            for (const float wrong :
                 {Limits::quiet_NaN(), Limits::infinity(), -Limits::infinity(), Limits::max()})
            {
                sample({.x = 0.0F, .y = wrong, .z = 0.0F}, LEVEL_UP);
                sample({}, {.x = wrong, .y = 0.0F, .z = 0.0F});
            }
        }

        /** @brief A turn of the compass */
        void compass(CompassState state, const std::optional<Vector3> &field)
        {
            m_manager.onCompassData({.state = state, .time = m_time, .magneticField = field});
        }

        void field(const Vector3 &value)
        {
            compass(CompassState::MEASURING, value);
        }

        /** @brief Samples of a still drone, a field every COMPASS_EVERY */
        void still(std::uint32_t samples,
                   const Vector3 &up = LEVEL_UP,
                   const std::optional<Vector3> &north = LEVEL_FIELD,
                   const Vector3 &rate = {})
        {
            for (std::uint32_t k = 1; k <= samples; ++k)
            {
                sample(rate, up);
                if (k % COMPASS_EVERY == 0 && north.has_value())
                {
                    field(*north);
                }
            }
        }

        /** @brief From nothing, the first orientation */
        void ready()
        {
            imuIs(ImuState::STARTING);
            imuIs(ImuState::MEASURING);
            still(AttitudeManager::START_SAMPLES);
            ASSERT_EQ(last().state, AttitudeState::READY);
            ASSERT_EQ(last().heading, HeadingState::CORRECTED);
        }

        /**
         * @brief Check that the heading drifts at the 1000th sample after an accepted field, then
         *        is corrected at the next one
         * @param compassTurn A sample and what comes from the compass, at each of its turns
         */
        void expectDrifts(const std::function<void()> &compassTurn)
        {
            field(LEVEL_FIELD);
            for (std::uint32_t k = 1; k < AttitudeManager::DRIFTING_SAMPLES; ++k)
            {
                if (k % COMPASS_EVERY == 0)
                {
                    compassTurn();
                }
                else
                {
                    sample({}, LEVEL_UP);
                }
            }
            EXPECT_EQ(last().heading, HeadingState::CORRECTED);

            sample({}, LEVEL_UP);
            EXPECT_EQ(last().heading, HeadingState::DRIFTING);
            EXPECT_EQ(last().state, AttitudeState::READY);
            EXPECT_TRUE(last().orientation.has_value());

            field(LEVEL_FIELD);
            sample({}, LEVEL_UP);
            EXPECT_EQ(last().heading, HeadingState::CORRECTED);
        }

        [[nodiscard]] const AttitudeData &last() const
        {
            return m_listener.data.back();
        }

        /** @brief The last angles told; none when no orientation was */
        [[nodiscard]] Angles lastAngles() const
        {
            EXPECT_TRUE(last().orientation.has_value());
            return anglesOf(last().orientation.value_or(Quaternion{}));
        }

        /** @brief The last angular rate told; none when it was empty */
        [[nodiscard]] Vector3 lastRate() const
        {
            EXPECT_TRUE(last().angularRate.has_value());
            return last().angularRate.value_or(Vector3{});
        }

        /** @brief The states told, a run of the same one once */
        [[nodiscard]] std::vector<AttitudeState> states() const
        {
            std::vector<AttitudeState> found;
            for (const AttitudeData &data : m_listener.data)
            {
                if (found.empty() || found.back() != data.state)
                {
                    found.push_back(data.state);
                }
            }
            return found;
        }

        act::timer::ManualTimerManager m_clock;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_clock, .logical = m_clock}, m_sink};
        RecordingAttitudeListener m_listener;
        AttitudeManager m_manager{m_diag, m_listener};
        ImuState m_imuState{ImuState::STARTING};
        /** @brief Far from zero, as the logical clock may be */
        act::os::Clock::time_point m_time{std::chrono::hours{3}};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the turns, the
    // durations and the limits are the cases themselves, each read where it is used

    TEST_F(AttitudeManagerTest, ReadyAtTheHundredthSample)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        still(99);

        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
        EXPECT_FALSE(last().orientation.has_value());
        EXPECT_FALSE(last().angularRate.has_value());

        sample({.x = 0.1F, .y = 0.2F, .z = 0.3F}, LEVEL_UP);

        ASSERT_EQ(m_listener.data.size(), 2U);
        EXPECT_EQ(last().state, AttitudeState::READY);
        EXPECT_EQ(last().heading, HeadingState::CORRECTED);
        EXPECT_EQ(last().time, m_time);
        EXPECT_FLOAT_EQ(lastRate().y, 0.2F);
        const Angles angles = lastAngles();
        EXPECT_NEAR(angles.roll, 0.0F, 0.01F);
        EXPECT_NEAR(angles.pitch, 0.0F, 0.01F);
        EXPECT_NEAR(between(angles.heading, 0.0F), 0.0F, 0.01F);

        still(10);
        EXPECT_EQ(m_listener.data.size(), 12U);
    }

    TEST_F(AttitudeManagerTest, AStartIsMadeFromTheMeanOfItsSamples)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        // Shaken along X: each sample is 11 degrees off, their mean is level.
        for (int k = 0; k < 50; ++k)
        {
            sample({}, {.x = 2.0F, .y = 0.0F, .z = 9.81F});
            sample({}, {.x = -2.0F, .y = 0.0F, .z = 9.81F});
        }

        ASSERT_EQ(last().state, AttitudeState::READY);
        EXPECT_NEAR(lastAngles().pitch, 0.0F, 0.01F);
    }

    TEST_F(AttitudeManagerTest, AnEmptySampleIsNotOneOfTheHundred)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        still(99);
        emptySample();

        EXPECT_EQ(m_listener.data.size(), 1U);

        still(1);
        EXPECT_EQ(last().state, AttitudeState::READY);
    }

    TEST_F(AttitudeManagerTest, AnEmptySampleGivesNoCallAndIsTurnedOver)
    {
        ready();
        const std::size_t before = m_listener.data.size();

        // A second to the left at 90 degrees a second, one sample in ten lost.
        for (int k = 1; k <= 1000; ++k)
        {
            if (k % 10 == 5)
            {
                emptySample();
            }
            else
            {
                sample({.x = 0.0F, .y = 0.0F, .z = 90.0F * DEG}, LEVEL_UP);
            }
        }

        EXPECT_EQ(m_listener.data.size(), before + 900U);
        EXPECT_NEAR(lastAngles().heading, 270.0F, 0.1F);
    }

    TEST_F(AttitudeManagerTest, ASampleThatIsNotFiniteIsNotOneOfTheHundred)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        still(50);
        notFiniteSamples();
        still(49);
        EXPECT_EQ(last().state, AttitudeState::STARTING);

        still(1);
        EXPECT_EQ(last().state, AttitudeState::READY);
        EXPECT_NEAR(lastAngles().roll, 0.0F, 0.01F);
        EXPECT_NEAR(lastAngles().pitch, 0.0F, 0.01F);
    }

    TEST_F(AttitudeManagerTest, ASampleThatIsNotFiniteGivesNoCallAndIsForgotten)
    {
        ready();
        const std::size_t before = m_listener.data.size();

        notFiniteSamples();
        EXPECT_EQ(m_listener.data.size(), before);
        EXPECT_EQ(m_sink.linesWith({"WARN", "attitude: a sample is not finite"}), 1U);

        still(100);
        EXPECT_EQ(m_listener.data.size(), before + 100U);
        EXPECT_NEAR(lastAngles().roll, 0.0F, 0.01F);
        EXPECT_NEAR(lastAngles().pitch, 0.0F, 0.01F);
        EXPECT_LT(between(lastAngles().heading, 0.0F), 0.01F);
    }

    TEST_F(AttitudeManagerTest, TheRateIsLessTheLearntOffset)
    {
        ready();

        still(10'000, LEVEL_UP, LEVEL_FIELD, {.x = 0.5F * DEG, .y = 0.0F, .z = 0.0F});

        EXPECT_FLOAT_EQ(lastRate().x, (0.5F * DEG) - m_manager.learntOffset().x);
        EXPECT_LT(std::fabs(lastRate().x), 0.25F * DEG);
    }

    TEST_F(AttitudeManagerTest, DriftsWhenTheCompassIsLost)
    {
        ready();
        expectDrifts([this] {
            sample({}, LEVEL_UP);
            compass(CompassState::LOST, std::nullopt);
        });
    }

    TEST_F(AttitudeManagerTest, DriftsWhenTheFieldsAreRefused)
    {
        ready();
        expectDrifts([this] {
            sample({}, LEVEL_UP);
            field({.x = 100.0F, .y = 0.0F, .z = 0.0F});
        });
    }

    TEST_F(AttitudeManagerTest, DriftsWhenTheCompassIsSilent)
    {
        // Its read never ends: the step is aborted, an empty sample and no call of the compass.
        ready();
        expectDrifts([this] { emptySample(); });
    }

    TEST_F(AttitudeManagerTest, DriftsAgainAfterARestart)
    {
        ready();
        still(1100, LEVEL_UP, std::nullopt);
        ASSERT_EQ(last().heading, HeadingState::DRIFTING);
        imuIs(ImuState::LOST);
        imuIs(ImuState::MEASURING);
        still(100);
        ASSERT_EQ(last().heading, HeadingState::CORRECTED);

        still(999, LEVEL_UP, std::nullopt);
        EXPECT_EQ(last().heading, HeadingState::CORRECTED);
        still(1, LEVEL_UP, std::nullopt);
        EXPECT_EQ(last().heading, HeadingState::DRIFTING);
    }

    TEST_F(AttitudeManagerTest, StartsWithoutACompass)
    {
        // The nose to the east: the north is to the left, along Y.
        const Vector3 east{.x = 0.0F, .y = 21.0F, .z = -43.0F};
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        still(100, LEVEL_UP, std::nullopt);

        EXPECT_EQ(last().state, AttitudeState::READY);
        EXPECT_EQ(last().heading, HeadingState::DRIFTING);
        EXPECT_LT(between(lastAngles().heading, 0.0F), 0.5F);

        field(east);
        sample({}, LEVEL_UP);

        EXPECT_EQ(last().heading, HeadingState::CORRECTED);
        EXPECT_LT(between(lastAngles().heading, 90.0F), 2.0F);
    }

    TEST_F(AttitudeManagerTest, TheImuLostTakesTheOrientationWithIt)
    {
        ready();
        const std::size_t before = m_listener.data.size();

        imuIs(ImuState::LOST);

        ASSERT_EQ(m_listener.data.size(), before + 1U);
        EXPECT_EQ(last().state, AttitudeState::LOST);
        EXPECT_EQ(last().time, m_time);
        EXPECT_FALSE(last().orientation.has_value());
        EXPECT_FALSE(last().angularRate.has_value());
        EXPECT_EQ(last().heading, HeadingState::DRIFTING);
    }

    TEST_F(AttitudeManagerTest, TheImuBackStartsFromNothing)
    {
        ready();
        still(5000, LEVEL_UP, LEVEL_FIELD, {.x = 0.5F * DEG, .y = 0.0F, .z = 0.0F});
        ASSERT_GT(m_manager.learntOffset().x, 0.0F);
        imuIs(ImuState::LOST);
        const std::size_t before = m_listener.data.size();

        // Back on its right side.
        imuIs(ImuState::MEASURING);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
        still(100, SIDE_UP, SIDE_FIELD);

        EXPECT_EQ(m_listener.data.size(), before + 2U);
        EXPECT_EQ(last().state, AttitudeState::READY);
        EXPECT_NEAR(lastAngles().roll, 90.0F, 0.1F);
        EXPECT_LT(between(lastAngles().heading, 0.0F), 0.1F);
        EXPECT_EQ(m_manager.learntOffset().x, 0.0F);
    }

    TEST_F(AttitudeManagerTest, AnImuThatFlapsIsNeverReady)
    {
        imuIs(ImuState::STARTING);
        for (int k = 0; k < 5; ++k)
        {
            imuIs(ImuState::MEASURING);
            still(50);
            imuIs(ImuState::LOST);
        }

        // STARTING and LOST in turn, each told once.
        EXPECT_EQ(m_listener.data.size(), 10U);
        EXPECT_EQ(states().size(), 10U);
        EXPECT_EQ(last().state, AttitudeState::LOST);
    }

    TEST_F(AttitudeManagerTest, AStartForgetsTheSamplesOfTheOneBefore)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        still(50);
        imuIs(ImuState::LOST);

        // Back on its side, with no field.
        imuIs(ImuState::MEASURING);
        still(99, SIDE_UP, std::nullopt);
        EXPECT_EQ(last().state, AttitudeState::STARTING);
        still(1, SIDE_UP, std::nullopt);

        EXPECT_EQ(last().state, AttitudeState::READY);
        EXPECT_EQ(last().heading, HeadingState::DRIFTING);
        EXPECT_NEAR(lastAngles().roll, 90.0F, 0.1F);
    }

    TEST_F(AttitudeManagerTest, AnImuMissingAtPowerUp)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::LOST);
        imuIs(ImuState::MEASURING);
        still(100);

        EXPECT_EQ(states(),
                  (std::vector{AttitudeState::STARTING,
                               AttitudeState::LOST,
                               AttitudeState::STARTING,
                               AttitudeState::READY}));
    }

    TEST_F(AttitudeManagerTest, AStartWithNoGravity)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        // Falling, on its side; then with exactly nothing measured.
        still(100, {.x = 0.0F, .y = 0.9F, .z = 0.0F});
        still(100, {});
        EXPECT_EQ(states(), (std::vector{AttitudeState::STARTING}));
        EXPECT_EQ(m_sink.linesWith({"WARN", "attitude: no gravity"}), 1U);

        still(100);

        EXPECT_EQ(last().state, AttitudeState::READY);
        EXPECT_NEAR(lastAngles().roll, 0.0F, 0.01F);
        EXPECT_NEAR(lastAngles().pitch, 0.0F, 0.01F);
    }

    TEST_F(AttitudeManagerTest, AStartWithLittleGravity)
    {
        imuIs(ImuState::STARTING);
        imuIs(ImuState::MEASURING);
        still(100, {.x = 0.0F, .y = 1.1F, .z = 0.0F}, std::nullopt);

        ASSERT_EQ(last().state, AttitudeState::READY);
        EXPECT_NEAR(lastAngles().roll, 90.0F, 0.1F);
    }

    TEST_F(AttitudeManagerTest, TheLogsSayWhyTheHeadingDrifts)
    {
        const Vector3 strong{.x = 100.0F, .y = 0.0F, .z = 0.0F};
        const Vector3 vertical{.x = 0.0F, .y = 0.0F, .z = -45.0F};
        ready();
        still(1000, LEVEL_UP, strong);
        EXPECT_EQ(m_sink.linesWith({"the heading drifts", "1000 samples", "not that of the Earth"}),
                  1U);
        field(LEVEL_FIELD);
        still(1000, LEVEL_UP, vertical);
        EXPECT_EQ(m_sink.linesWith({"the heading drifts", "1000 samples", "too vertical"}), 1U);
        field(LEVEL_FIELD);
        still(1000, LEVEL_UP, std::nullopt);
        EXPECT_EQ(m_sink.linesWith({"the heading drifts", "1000 samples", "none came"}), 1U);

        // The same at a start.
        for (const auto &north : {std::optional{strong}, std::optional{vertical}, {}})
        {
            imuIs(ImuState::LOST);
            imuIs(ImuState::MEASURING);
            still(100, LEVEL_UP, north);
        }
        EXPECT_EQ(m_sink.linesWith({"ready, the heading drifts", "not that of the Earth"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"ready, the heading drifts", "too vertical"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"ready, the heading drifts", "none came"}), 1U);
    }

    TEST_F(AttitudeManagerTest, EachChangeIsLoggedOnce)
    {
        ready();
        still(1100, LEVEL_UP, std::nullopt);
        field(LEVEL_FIELD);
        still(50);
        imuIs(ImuState::LOST);
        imuIs(ImuState::MEASURING);
        still(200, LEVEL_UP, std::nullopt);

        EXPECT_EQ(m_sink.linesWith({"INFO", "attitude: starting"}), 2U);
        EXPECT_EQ(m_sink.linesWith({"INFO", "attitude: ready, the heading corrected"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"WARN", "attitude: the heading drifts", "1000 samples"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"INFO", "attitude: the heading is corrected"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"WARN", "attitude: lost"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"INFO", "attitude: ready, the heading drifts"}), 1U);
        EXPECT_EQ(m_sink.lines.size(), 7U);
    }

    TEST(AttitudeStateNameTest, EachStateHasItsName)
    {
        EXPECT_EQ(attitudeStateName(AttitudeState::STARTING), "starting");
        EXPECT_EQ(attitudeStateName(AttitudeState::READY), "ready");
        EXPECT_EQ(attitudeStateName(AttitudeState::LOST), "lost");
        EXPECT_EQ(headingStateName(HeadingState::DRIFTING), "drifting");
        EXPECT_EQ(headingStateName(HeadingState::CORRECTED), "corrected");
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude_estimation
