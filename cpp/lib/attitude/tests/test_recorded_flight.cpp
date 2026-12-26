#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "recorded_flight.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace quadrille::attitude
{
namespace
{

    using std::chrono_literals::operator""ms;
    using Time = act::os::Clock::time_point;

    /** @brief The columns that a replay needs, not in the order of the telemetry, among others */
    const std::string COLUMNS = "sim.position.z [m],time,imu.mag.x [uT],imu.mag.y [uT],"
                                "imu.mag.z [uT],imu.accel.x [m/s^2],imu.accel.y [m/s^2],"
                                "imu.accel.z [m/s^2],lost,imu.gyro.x [rad/s],imu.gyro.y [rad/s],"
                                "imu.gyro.z [rad/s],attitude.thrusts.rear_right,"
                                "attitude.thrusts.front_left,attitude.thrusts.rear_left,"
                                "attitude.thrusts.front_right,sim.angles.roll [deg],"
                                "sim.angles.pitch [deg],sim.angles.heading [deg],"
                                "attitude.setpoint.throttle\n";

    /** @brief A row with every value; its time is 1.002 s */
    const std::string FULL =
        "3.5,1.002000,21,22,23,0.1,0.2,9.8,0,1,2,3,0.4,0.3,0.2,0.1,0,0,90,0.25\n";

    /** @brief A row with its time only, 1.003 s, and a measure half there */
    const std::string BARE = ",1.003000,,,,0.1,,9.8,,,,,,,,,,,,\n";

    /** @brief What came of a reading */
    struct Reading
    {
        RecordingResult result{RecordingResult::OK}; ///< What it answered
        std::vector<RecordedRow> rows;               ///< The rows it gave
        std::string error;                           ///< The reason it gave
    };

    Reading read(const std::string &text)
    {
        Reading reading;
        std::istringstream csv(text);
        reading.result = readRecording(csv, reading.rows, reading.error);
        return reading;
    }

    void expectVector(const imu::Vector3 &actual, const imu::Vector3 &expected)
    {
        EXPECT_FLOAT_EQ(actual.x, expected.x);
        EXPECT_FLOAT_EQ(actual.y, expected.y);
        EXPECT_FLOAT_EQ(actual.z, expected.z);
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the cells and
    // the angles are the cases themselves, each read where it is used

    TEST(RecordedFlightTest, ReadsTheColumnsWhateverTheirOrder)
    {
        const Reading reading = read(COLUMNS + FULL + BARE);

        ASSERT_EQ(reading.result, RecordingResult::OK) << reading.error;
        ASSERT_EQ(reading.rows.size(), 2U);
        const RecordedRow &full = reading.rows.front();
        EXPECT_EQ(full.time, Time{1002ms});
        expectVector(full.field.value_or(imu::Vector3{}), {.x = 21.0F, .y = 22.0F, .z = 23.0F});
        expectVector(full.acceleration.value_or(imu::Vector3{}), {.x = 0.1F, .y = 0.2F, .z = 9.8F});
        expectVector(full.angularRate.value_or(imu::Vector3{}), {.x = 1.0F, .y = 2.0F, .z = 3.0F});
        const motor::MotorThrusts thrusts = full.thrusts.value_or(motor::MotorThrusts{});
        EXPECT_FLOAT_EQ(thrusts.frontRight, 0.1F);
        EXPECT_FLOAT_EQ(thrusts.rearLeft, 0.2F);
        EXPECT_FLOAT_EQ(thrusts.frontLeft, 0.3F);
        EXPECT_FLOAT_EQ(thrusts.rearRight, 0.4F);
        EXPECT_FLOAT_EQ(full.throttle.value_or(0.0F), 0.25F);
        EXPECT_FLOAT_EQ(full.height.value_or(0.0F), 3.5F);
        EXPECT_NEAR(anglesOf(full.exact.value_or(Quaternion{})).heading, 90.0F, 0.01F);
    }

    TEST(RecordedFlightTest, AMeasureWithAnEmptyCellIsEmpty)
    {
        const Reading reading = read(COLUMNS + BARE);

        ASSERT_EQ(reading.result, RecordingResult::OK) << reading.error;
        ASSERT_EQ(reading.rows.size(), 1U);
        const RecordedRow &bare = reading.rows.front();
        EXPECT_EQ(bare.time, Time{1003ms});
        EXPECT_FALSE(bare.angularRate.has_value());
        EXPECT_FALSE(bare.acceleration.has_value());
        EXPECT_FALSE(bare.field.has_value());
        EXPECT_FALSE(bare.thrusts.has_value());
        EXPECT_FALSE(bare.throttle.has_value());
        EXPECT_FALSE(bare.exact.has_value());
        EXPECT_FALSE(bare.height.has_value());
    }

    TEST(RecordedFlightTest, AMissingColumnIsNamed)
    {
        const Reading reading = read(COLUMNS.substr(COLUMNS.find(',') + 1) + FULL);

        EXPECT_EQ(reading.result, RecordingResult::NO_COLUMN);
        EXPECT_NE(reading.error.find("sim.position.z"), std::string::npos) << reading.error;
    }

    TEST(RecordedFlightTest, ACellThatIsNotANumberGivesItsLine)
    {
        for (const std::string wrong : {"0.1x", "x", "nan", "inf", " 1"})
        {
            const Reading reading =
                read(std::string(COLUMNS).append(FULL).append(wrong).append(BARE));

            EXPECT_EQ(reading.result, RecordingResult::NOT_A_NUMBER) << wrong;
            EXPECT_NE(reading.error.find("line 3"), std::string::npos) << reading.error;
        }
    }

    TEST(RecordedFlightTest, ALineWithAnotherCountOfCellsIsRefused)
    {
        for (const std::string wrong : {"1.0,2.0\n", ",,,,,,,,,,,,,,,,,,,,\n", "\n"})
        {
            const Reading reading =
                read(std::string(COLUMNS).append(FULL).append(wrong).append(FULL));

            EXPECT_EQ(reading.result, RecordingResult::WRONG_LINE);
            EXPECT_NE(reading.error.find("line 3"), std::string::npos) << reading.error;
        }
    }

    TEST(RecordedFlightTest, ALastLineCutIsLeftOut)
    {
        const std::string whole = COLUMNS + FULL + FULL;

        // In its middle, then at its last cell, whose 90 may be the start of 90.5.
        for (const std::size_t missing : {std::size_t{20}, std::size_t{1}})
        {
            const Reading reading = read(whole.substr(0, whole.size() - missing));

            ASSERT_EQ(reading.result, RecordingResult::OK) << reading.error;
            EXPECT_EQ(reading.rows.size(), 1U);
        }
    }

    TEST(RecordedFlightTest, AFileWithoutARowIsRefused)
    {
        EXPECT_EQ(read(COLUMNS).result, RecordingResult::NO_ROW);
        EXPECT_EQ(read("").result, RecordingResult::NO_COLUMN);
    }

    TEST(RecordedFlightTest, TheAnglesAreReadBack)
    {
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a run is reproducible
        std::mt19937 random(1);
        std::uniform_real_distribution<float> parts(-3.0F, 3.0F);
        for (int draw = 0; draw < 20; ++draw)
        {
            const float x = parts(random);
            const float y = parts(random);
            const float z = parts(random);
            const Quaternion drawn = fromRotation({.x = x, .y = y, .z = z});

            const Quaternion gap = product(inverse(drawn), orientationOf(anglesOf(drawn)));

            const float turned =
                2.0F * std::atan2(std::hypot(gap.x, gap.y, gap.z), std::fabs(gap.w));
            EXPECT_LT(turned * 180.0F / std::numbers::pi_v<float>, 0.01F) << draw;
        }
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
