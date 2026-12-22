#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"

#include <gtest/gtest.h>

#include <array>
#include <numbers>

namespace quadrille::attitude_estimation
{
namespace
{

    using imu::Vector3;

    constexpr float NEAR = 1e-5F;
    constexpr float QUARTER = std::numbers::pi_v<float> / 2.0F;

    constexpr Vector3 X{.x = 1.0F, .y = 0.0F, .z = 0.0F};
    constexpr Vector3 Y{.x = 0.0F, .y = 1.0F, .z = 0.0F};
    constexpr Vector3 Z{.x = 0.0F, .y = 0.0F, .z = 1.0F};

    void expectNear(const Vector3 &actual, const Vector3 &expected)
    {
        EXPECT_NEAR(actual.x, expected.x, NEAR);
        EXPECT_NEAR(actual.y, expected.y, NEAR);
        EXPECT_NEAR(actual.z, expected.z, NEAR);
    }

    TEST(RotationsTest, AQuarterTurnAroundEachAxis)
    {
        expectNear(rotate(fromRotation({.x = QUARTER, .y = 0.0F, .z = 0.0F}), Y), Z);
        expectNear(rotate(fromRotation({.x = 0.0F, .y = QUARTER, .z = 0.0F}), Z), X);
        expectNear(rotate(fromRotation({.x = 0.0F, .y = 0.0F, .z = QUARTER}), X), Y);
    }

    TEST(RotationsTest, TheProductTurnsByTheSecondFirst)
    {
        const Quaternion a = fromRotation({.x = 0.0F, .y = 0.0F, .z = 0.7F});
        const Quaternion b = fromRotation({.x = 1.1F, .y = 0.0F, .z = 0.0F});
        const Vector3 vector{.x = 0.3F, .y = -0.5F, .z = 0.8F};

        expectNear(rotate(product(a, b), vector), rotate(a, rotate(b, vector)));
        // Around X, then Z: not the same as around Z, then X.
        expectNear(rotate(product(fromRotation({.x = 0.0F, .y = 0.0F, .z = QUARTER}),
                                  fromRotation({.x = QUARTER, .y = 0.0F, .z = 0.0F})),
                          Y),
                   Z);
    }

    TEST(RotationsTest, TheInverseUndoesATurn)
    {
        const Quaternion turn = fromRotation({.x = 0.4F, .y = -0.9F, .z = 1.3F});
        const Vector3 vector{.x = 0.3F, .y = -0.5F, .z = 0.8F};

        expectNear(rotate(inverse(turn), rotate(turn, vector)), vector);
    }

    TEST(RotationsTest, ANormalizedQuaternionIsTheSameTurn)
    {
        const Quaternion long3{.w = 0.0F, .x = 0.0F, .y = 0.0F, .z = 3.0F};

        const Quaternion turn = normalized(long3);

        EXPECT_NEAR(turn.z, 1.0F, NEAR);
        expectNear(rotate(turn, X), {.x = -1.0F, .y = 0.0F, .z = 0.0F});
    }

    TEST(RotationsTest, ATinyTurnAndNoTurn)
    {
        const Quaternion tiny = fromRotation({.x = 1e-6F, .y = 0.0F, .z = 0.0F});
        EXPECT_FLOAT_EQ(tiny.x, 5e-7F);
        EXPECT_FLOAT_EQ(tiny.w, 1.0F);

        const Quaternion none = fromRotation({});
        EXPECT_FLOAT_EQ(none.w, 1.0F);
        EXPECT_FLOAT_EQ(none.x, 0.0F);
        EXPECT_FLOAT_EQ(none.y, 0.0F);
        EXPECT_FLOAT_EQ(none.z, 0.0F);
    }

    TEST(RotationsTest, TheOrientationFromUpAndNorth)
    {
        // The six faces up, each at four headings.
        const std::array<Vector3, 6> faces{{{},
                                            {.x = QUARTER, .y = 0.0F, .z = 0.0F},
                                            {.x = -QUARTER, .y = 0.0F, .z = 0.0F},
                                            {.x = 0.0F, .y = QUARTER, .z = 0.0F},
                                            {.x = 0.0F, .y = -QUARTER, .z = 0.0F},
                                            {.x = 2.0F * QUARTER, .y = 0.0F, .z = 0.0F}}};
        for (const Vector3 &face : faces)
        {
            for (const float heading : {0.1F, 1.7F, 3.2F, 4.9F})
            {
                const Quaternion expected =
                    product(fromRotation({.x = 0.0F, .y = 0.0F, .z = heading}), fromRotation(face));

                const Quaternion found =
                    fromUpAndNorth(rotate(inverse(expected), Z), rotate(inverse(expected), Y));

                // The same turn: a quaternion and its opposite are.
                expectNear(rotate(found, X), rotate(expected, X));
                expectNear(rotate(found, Y), rotate(expected, Y));
                expectNear(rotate(found, Z), rotate(expected, Z));
            }
        }
    }

} // namespace
} // namespace quadrille::attitude_estimation
