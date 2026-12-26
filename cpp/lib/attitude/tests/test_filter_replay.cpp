#include "attitude/models/angles.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "broken_attitude_filter.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "filter_replay.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "recorded_flight.hpp"
#include "recording_attitude_filter.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <chrono>
#include <cstddef>
#include <vector>

namespace quadrille::attitude
{
namespace
{

    using std::chrono_literals::operator""ms;
    using Time = act::os::Clock::time_point;

    constexpr motor::MotorThrusts HALF{
        .frontRight = 0.5F, .rearLeft = 0.5F, .frontLeft = 0.5F, .rearRight = 0.5F};

    constexpr float HALF_THROTTLE = 0.5F;

    constexpr float WHOLE_TURN = 360.0F; ///< In degrees

    /** @brief What a drone at rest measures, its nose to the north, level */
    constexpr imu::Vector3 LEVEL_UP{.x = 0.0F, .y = 0.0F, .z = 9.81F};
    constexpr imu::Vector3 LEVEL_FIELD{.x = 21.0F, .y = 0.0F, .z = -43.0F};

    /** @brief A recording of a drone, level, its nose to the north, that the tests make row by row
     */
    class FilterReplayTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Rows a millisecond apart, that measure a still, level drone, from after the last
         *         one */
        void rows(int count,
                  const motor::MotorThrusts &thrusts,
                  float height,
                  float throttle = HALF_THROTTLE)
        {
            constexpr int COMPASS_EVERY = 14;
            for (int k = 0; k < count; ++k)
            {
                m_time += 1ms;
                RecordedRow row{.time = m_time,
                                .angularRate = imu::Vector3{},
                                .acceleration = LEVEL_UP,
                                .field = {},
                                .thrusts = thrusts,
                                .throttle = throttle,
                                .exact = orientationOf(Angles{}),
                                .height = height};
                if (m_rows.size() % COMPASS_EVERY == 0)
                {
                    row.field = LEVEL_FIELD;
                }
                m_rows.push_back(row);
            }
        }

        /** @brief Make the exact orientation of some rows roll, and turn to the left, in degrees */
        void lean(std::size_t first, std::size_t count, float roll, float left)
        {
            for (std::size_t k = first; k < first + count; ++k)
            {
                m_rows[k].exact =
                    orientationOf({.roll = roll, .pitch = 0.0F, .heading = WHOLE_TURN - left});
            }
        }

        std::vector<FlightFigures> played(AbsAttitudeFilter &filter)
        {
            return replay(filter, m_rows, m_diag);
        }

        act::timer::ManualTimerManager m_clock;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_clock, .logical = m_clock}, m_sink};
        ComplementaryFilter m_filter;
        Time m_time{std::chrono::hours{1}};
        std::vector<RecordedRow> m_rows;
    };

    void expectNear(const GapFigures &actual, const GapFigures &expected)
    {
        constexpr float NEAR = 0.1F; // degrees
        EXPECT_NEAR(actual.median, expected.median, NEAR);
        EXPECT_NEAR(actual.largest, expected.largest, NEAR);
        EXPECT_NEAR(actual.last, expected.last, NEAR);
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the counts,
    // the heights and the limits are the cases themselves, each read where it is used

    TEST_F(FilterReplayTest, EachFlightHasItsFigures)
    {
        rows(200, {}, 0.0F);
        rows(300, HALF, 0.2F); // Never up: the ground does not end it.
        rows(50, {}, 0.2F);
        rows(100, HALF, 2.0F);

        const std::vector<FlightFigures> flights = played(m_filter);

        ASSERT_EQ(flights.size(), 2U);
        EXPECT_EQ(flights[0].start, m_rows[200].time);
        EXPECT_EQ(flights[0].end, m_rows[499].time);
        EXPECT_EQ(flights[1].start, m_rows[550].time);
        EXPECT_EQ(flights[1].end, m_rows[649].time);
    }

    TEST_F(FilterReplayTest, AFlightEndsAtTheGround)
    {
        rows(200, {}, 0.0F);
        rows(100, HALF, 0.05F); // On the ground still: it takes off.
        rows(100, HALF, 1.0F);
        rows(100, HALF, 0.05F);

        const std::vector<FlightFigures> flights = played(m_filter);

        ASSERT_EQ(flights.size(), 1U);
        EXPECT_EQ(flights[0].start, m_rows[200].time);
        EXPECT_EQ(flights[0].end, m_rows[399].time);
    }

    TEST_F(FilterReplayTest, AStillDroneHasNoGap)
    {
        rows(200, {}, 0.0F);
        rows(300, HALF, 1.0F);

        const std::vector<FlightFigures> flights = played(m_filter);

        ASSERT_EQ(flights.size(), 1U);
        EXPECT_LT(flights[0].tilt.largest, 0.1F);
        EXPECT_LT(flights[0].heading.largest, 0.1F);
        EXPECT_EQ(flights[0].notNumbers, 0U);
    }

    TEST_F(FilterReplayTest, TheFiguresAreThoseOfTheGaps)
    {
        rows(200, {}, 0.0F);
        rows(101, HALF, 1.0F);
        // The exact one leans, and the filter is told nothing of it: 60 rows, 40, then one.
        lean(200, 60, 2.0F, 4.0F);
        lean(260, 40, 5.0F, 10.0F);
        lean(300, 1, 3.0F, 6.0F);

        const std::vector<FlightFigures> flights = played(m_filter);

        ASSERT_EQ(flights.size(), 1U);
        expectNear(flights[0].tilt, {.median = 2.0F, .largest = 5.0F, .last = 3.0F});
        expectNear(flights[0].heading, {.median = 4.0F, .largest = 10.0F, .last = 6.0F});
    }

    TEST_F(FilterReplayTest, AFilterThatGivesNoNumberIsCounted)
    {
        rows(200, {}, 0.0F);
        rows(300, HALF, 1.0F);
        BrokenAttitudeFilter broken;

        const std::vector<FlightFigures> flights = played(broken);

        ASSERT_EQ(flights.size(), 1U);
        EXPECT_EQ(flights[0].notNumbers, 300U);
        EXPECT_EQ(flights[0].tilt.largest, 0.0F);
    }

    TEST_F(FilterReplayTest, TheFilterIsGivenWhatItWasGivenInFlight)
    {
        rows(200, {}, 0.0F);
        rows(3, HALF, 1.0F);
        m_rows[201].angularRate = imu::Vector3{.x = 1.0F, .y = 2.0F, .z = 3.0F};
        RecordingAttitudeFilter filter;

        static_cast<void>(played(filter));

        // From the sample that follows its start, each with the thrusts of the row before.
        ASSERT_EQ(filter.starts, 1);
        ASSERT_EQ(filter.samples.size(), 203U - AttitudeEstimator::START_SAMPLES);
        const std::size_t last = filter.samples.size() - 1;
        EXPECT_EQ(filter.samples[last - 2].thrusts.frontRight, 0.0F);
        EXPECT_EQ(filter.samples[last - 1].thrusts.frontRight, 0.5F);
        EXPECT_EQ(filter.samples[last - 1].angularRate.y, 2.0F);
        EXPECT_FLOAT_EQ(filter.samples[last].span, 0.001F);
        // The rows 0 to 98 gather for the start: the last of their fields is given with it.
        EXPECT_EQ(filter.fields.size(), 7U);
    }

    TEST_F(FilterReplayTest, TheTakeOffIsThatOfTheThrottle)
    {
        rows(200, {}, 0.0F); // Cut: the throttle says nothing
        rows(2, HALF, 0.0F, 0.0F);
        rows(2, HALF, 1.0F, 0.2F);
        rows(2, HALF, 1.0F, 0.0F);
        rows(2, {}, 1.0F);
        RecordingAttitudeFilter filter;

        static_cast<void>(played(filter));

        std::vector<bool> takenOff;
        for (std::size_t k = filter.samples.size() - 8; k < filter.samples.size(); ++k)
        {
            takenOff.push_back(filter.samples[k].hasTakenOff);
        }
        // Each is given that of the row before.
        const std::vector<bool> expected{false, false, false, true, true, true, true, false};
        EXPECT_EQ(takenOff, expected);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
