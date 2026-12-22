#include "imu/models/imu_config.hpp"
#include "imu/models/mounting.hpp"
#include "imu/models/sensor_calibration.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/imu_correction.hpp"
#include "imu/types/axis.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace quadrille::imu
{
namespace
{

    constexpr float NEAR = 1e-4F;
    constexpr float GRAVITY = 9.81F;

    constexpr Vector3 RAW{.x = 1.0F, .y = 2.0F, .z = 3.0F};

    /** @brief The mounting of the drone: the X arrow of the sensors to the left, their chips up */
    constexpr Mounting DRONE{.forward = Axis::MINUS_Y, .left = Axis::PLUS_X, .up = Axis::PLUS_Z};

    /** @brief The same value on the three axes */
    constexpr Vector3 all(float value)
    {
        return {.x = value, .y = value, .z = value};
    }

    void expectNear(const Vector3 &actual, const Vector3 &expected)
    {
        EXPECT_NEAR(actual.x, expected.x, NEAR);
        EXPECT_NEAR(actual.y, expected.y, NEAR);
        EXPECT_NEAR(actual.z, expected.z, NEAR);
    }

    TEST(ImuCorrectionTest, NothingIsCorrectedByDefault)
    {
        const ImuCorrection correction{ImuConfig{}};

        expectNear(correction.angularRate(RAW), RAW);
        expectNear(correction.acceleration(RAW), RAW);
        expectNear(correction.magneticField(RAW), RAW);
    }

    TEST(ImuCorrectionTest, EachSensorHasItsOffsetAndScale)
    {
        constexpr ImuConfig config{
            .mounting = {},
            .gyroscope = {.offset = {.x = 1.0F, .y = 2.0F, .z = 3.0F}, .scale = all(2.0F)},
            .accelerometer = {.offset = {.x = 4.0F, .y = 5.0F, .z = 6.0F}, .scale = all(3.0F)},
            .compass = {.offset = {.x = 7.0F, .y = 8.0F, .z = 9.0F}, .scale = all(4.0F)},
            .up = {},
        };
        constexpr Vector3 raw{.x = 11.0F, .y = 12.0F, .z = 13.0F};
        constexpr Vector3 rate = all(20.0F);
        constexpr Vector3 acceleration = all(21.0F);
        constexpr Vector3 field = all(16.0F);

        const ImuCorrection correction{config};

        expectNear(correction.angularRate(raw), rate);
        expectNear(correction.acceleration(raw), acceleration);
        expectNear(correction.magneticField(raw), field);
    }

    TEST(ImuCorrectionTest, EachAxisHasItsOwnScale)
    {
        constexpr Vector3 scale{.x = 2.0F, .y = 3.0F, .z = 4.0F};
        constexpr Vector3 scaled{.x = 2.0F, .y = 6.0F, .z = 12.0F};
        ImuConfig config;
        config.accelerometer.scale = scale;

        expectNear(ImuCorrection{config}.acceleration(RAW), scaled);
    }

    TEST(ImuCorrectionTest, TheMountingOfTheDrone)
    {
        ImuConfig config;
        config.mounting = DRONE;
        const ImuCorrection correction{config};
        constexpr Vector3 turned{.x = -2.0F, .y = 1.0F, .z = 3.0F};

        expectNear(correction.angularRate(RAW), turned);
        expectNear(correction.acceleration(RAW), turned);
        expectNear(correction.magneticField(RAW), turned);
    }

    TEST(ImuCorrectionTest, TheCalibrationComesBeforeTheMounting)
    {
        constexpr SensorCalibration calibration{.offset = {.x = 1.0F, .y = 0.0F, .z = 0.0F},
                                                .scale = {.x = 1.0F, .y = 5.0F, .z = 1.0F}};
        constexpr Vector3 corrected{.x = -10.0F, .y = 0.0F, .z = 3.0F};
        ImuConfig config;
        config.mounting = DRONE;
        config.accelerometer = calibration;

        expectNear(ImuCorrection{config}.acceleration(RAW), corrected);
    }

    TEST(ImuCorrectionTest, TheLevelPutsUpOnZ)
    {
        constexpr Vector3 up{.x = 0.05F, .y = -0.03F, .z = 0.998F};
        const float length = std::sqrt((up.x * up.x) + (up.y * up.y) + (up.z * up.z));
        ImuConfig config;
        config.mounting = DRONE;
        config.up = up;
        const ImuCorrection correction{config};
        const Vector3 gravity{.x = up.x * GRAVITY, .y = up.y * GRAVITY, .z = up.z * GRAVITY};

        expectNear(correction.acceleration(gravity), {.z = length * GRAVITY});
        expectNear(correction.angularRate(up), {.z = length});
        expectNear(correction.magneticField(up), {.z = length});
    }

    TEST(ImuCorrectionTest, TheLevelTurnsAsLittleAsItCan)
    {
        // Tilted around the X of the drone, which is -Y of the sensors.
        constexpr float angle = 3.0F * std::numbers::pi_v<float> / 180.0F;
        ImuConfig config;
        config.mounting = DRONE;
        config.up = Vector3{.x = std::sin(angle), .y = 0.0F, .z = std::cos(angle)};
        const ImuCorrection correction{config};

        expectNear(correction.acceleration({.y = -1.0F}), {.x = 1.0F});
    }

    TEST(ImuConfigTest, AMountingIsATurn)
    {
        EXPECT_TRUE(isTurn(Mounting{}));
        EXPECT_TRUE(isTurn(DRONE));
        EXPECT_TRUE(isTurn({.forward = Axis::PLUS_X, .left = Axis::MINUS_Y, .up = Axis::MINUS_Z}));
        EXPECT_FALSE(isTurn({.forward = Axis::PLUS_X, .left = Axis::PLUS_X, .up = Axis::PLUS_Z}));
        EXPECT_FALSE(isTurn({.forward = Axis::PLUS_X, .left = Axis::MINUS_Y, .up = Axis::PLUS_Z}));
    }

    TEST(ImuConfigTest, IsValid)
    {
        EXPECT_TRUE(isValid(ImuConfig{}));

        ImuConfig mirrored;
        mirrored.mounting.left = Axis::MINUS_Y;
        EXPECT_FALSE(isValid(mirrored));

        ImuConfig unscaled;
        unscaled.compass.scale.y = 0.0F;
        EXPECT_FALSE(isValid(unscaled));

        constexpr Vector3 tilted{.x = 0.1F, .y = 0.0F, .z = 1.0F};
        constexpr Vector3 tooTilted{.x = 0.6F, .y = 0.0F, .z = 1.0F};
        constexpr Vector3 down{.x = 0.0F, .y = 0.0F, .z = -1.0F};
        ImuConfig level;
        level.up = tilted;
        EXPECT_TRUE(isValid(level));
        level.up = tooTilted;
        EXPECT_FALSE(isValid(level));
        level.up = down;
        EXPECT_FALSE(isValid(level));
        level.up = Vector3{};
        EXPECT_FALSE(isValid(level));
    }

} // namespace
} // namespace quadrille::imu
