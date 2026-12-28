#include "window/chase_view.hpp"

#include <gtest/gtest.h>

#include <gz/math/Angle.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <numbers>
#include <optional>

namespace quadrille::sim
{
namespace
{

    using gz::math::Pose3d;
    using gz::math::Quaterniond;
    using gz::math::Vector3d;

    /** @brief How often the poses come from Gazebo, and the images by default, in Hz */
    constexpr double POSE_RATE = 60.0;

    /** @brief How often a fast screen draws an image, in Hz */
    constexpr double FAST_RATE = 144.0;

    /** @brief The place of the camera of a drone that rests, in metres, and how far from it the
     *         camera gets at most */
    constexpr double BEHIND = 1.5;
    constexpr double ABOVE = 0.6;
    constexpr double FARTHEST = 0.7;

    /** @brief Angles, in degrees */
    constexpr double HALF_ROUND = 180.0;
    constexpr double ROUND = 360.0;
    constexpr double HARDLY = 0.1;
    constexpr double A_LITTLE = 20.0;

    /** @brief The rate of a flip, in degrees per second, and how long it takes, in seconds */
    constexpr double FLIP_RATE = 670.0;
    constexpr double FLIP_TIME = ROUND / FLIP_RATE;

    /** @brief Times, in seconds */
    constexpr double A_SECOND = 1.0;
    constexpr double TWO_SECONDS = 2.0;

    /** @brief What is close enough, in metres, then in metres, radians or a unit vector */
    constexpr double A_CENTIMETRE = 0.01;
    constexpr double EXACT = 1e-6;

    /** @brief A drone far from the ground */
    const Vector3d IN_THE_AIR{0.0, 0.0, 5.0};

    double radians(double degrees)
    {
        return degrees * std::numbers::pi / HALF_ROUND;
    }

    double degrees(double radians)
    {
        return radians * HALF_ROUND / std::numbers::pi;
    }

    /** @brief A turn about an axis, in degrees */
    Quaterniond turn(const Vector3d &axis, double angle)
    {
        return {axis.Normalized(), radians(angle)};
    }

    /** @brief A level drone, its heading in degrees */
    Quaterniond heading(double angle)
    {
        return turn(Vector3d::UnitZ, angle);
    }

    /** @brief The place of the camera of a drone that rests, its heading in degrees */
    Vector3d placeOf(const Vector3d &drone, double heading = 0.0)
    {
        return drone + Vector3d{-BEHIND * std::cos(radians(heading)),
                                -BEHIND * std::sin(radians(heading)),
                                ABOVE};
    }

    /** @brief The angle between two headings, in degrees, the short way */
    double apart(double one, double other)
    {
        const gz::math::Angle angle{radians(one - other)};
        return std::abs(degrees(angle.Normalized().Radian()));
    }

    /** @brief A window that draws a drone, its camera moved by the view under test */
    class ChaseViewTest : public testing::Test
    {
      protected:
        /**
         * @brief Draw the next image
         * @param drone The pose of the drone in it
         * @param rate The images drawn in a second
         * @return Whether the camera has moved
         */
        bool draw(const Pose3d &drone, double rate = POSE_RATE)
        {
            m_now += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>{1.0 / rate});
            const std::optional<Pose3d> camera = m_view.update(drone, m_now);
            m_camera = camera.value_or(m_camera);
            return camera.has_value();
        }

        /**
         * @brief Draw a flight
         * @param seconds How long it takes
         * @param flight The pose of the drone, from the time since its start, in seconds
         * @param check What to check after each image, from the same time
         */
        void fly(
            double seconds,
            const std::function<Pose3d(double)> &flight,
            const std::function<void(double)> &check = [](double) {})
        {
            const int images = static_cast<int>(std::ceil(seconds * POSE_RATE));
            for (int image = 0; image < images; ++image)
            {
                const double time = image / POSE_RATE;
                draw(flight(time));
                check(time);
            }
        }

        /** @brief Draw a drone that does not move, for a time in seconds */
        void rest(const Pose3d &drone, double seconds)
        {
            fly(seconds, [&drone](double) { return drone; });
        }

        /** @brief Start again with a view that has seen nothing */
        void restart()
        {
            m_view = ChaseView{};
        }

        /** @return The heading of the camera, in degrees */
        [[nodiscard]] double cameraHeading() const
        {
            return degrees(m_camera.Rot().Yaw());
        }

        ChaseView m_view;
        Pose3d m_camera; ///< Where the last move put it
        std::chrono::steady_clock::time_point m_now;
    };

    TEST_F(ChaseViewTest, StartsInPlace)
    {
        const Vector3d drone{3.0, 4.0, 2.0};
        const Vector3d place{3.0, 2.5, 2.6};
        constexpr double NORTH = 90.0;

        ASSERT_TRUE(draw({drone, heading(NORTH)}));

        EXPECT_NEAR(m_camera.Pos().Distance(place), 0.0, EXACT);
        EXPECT_NEAR(m_camera.Rot().Roll(), 0.0, EXACT);
        // The drone is in the middle of the image: on the X axis of the camera.
        const Vector3d seen =
            m_camera.Rot().RotateVectorReverse(drone - m_camera.Pos()).Normalized();
        EXPECT_NEAR(seen.Distance(Vector3d::UnitX), 0.0, EXACT);
    }

    TEST_F(ChaseViewTest, IsLevelWhateverTheTilt)
    {
        constexpr double TILT = 60.0;
        for (const Vector3d &axis : {Vector3d::UnitX, Vector3d::UnitY})
        {
            rest({IN_THE_AIR, Quaterniond::Identity}, A_SECOND);
            const Quaterniond tilted = turn(axis, TILT);
            fly(
                A_SECOND,
                [&tilted](double) { return Pose3d{IN_THE_AIR, tilted}; },
                [this](double) { EXPECT_NEAR(m_camera.Rot().Roll(), 0.0, EXACT); });
            EXPECT_LT(m_camera.Pos().Distance(placeOf(IN_THE_AIR)), A_CENTIMETRE);
        }
    }

    TEST_F(ChaseViewTest, StaysCloseAtAnySpeed)
    {
        constexpr double SPEED = 80.0;
        const std::array<Vector3d, 4> directions{Vector3d::UnitX,
                                                 -Vector3d::UnitX,
                                                 Vector3d::UnitY,
                                                 Vector3d::UnitZ};
        for (const Vector3d &direction : directions)
        {
            restart();
            const auto droneAt = [&direction](double time) {
                return IN_THE_AIR + (direction * SPEED * time);
            };
            fly(
                TWO_SECONDS,
                [&droneAt](double time) { return Pose3d{droneAt(time), Quaterniond::Identity}; },
                [this, &droneAt](double time) {
                    const Vector3d drone = droneAt(time);
                    EXPECT_LE(m_camera.Pos().Distance(placeOf(drone)), FARTHEST + EXACT);
                    // Behind it, even when it flies backward.
                    EXPECT_LT(m_camera.Pos().X(), drone.X() - FARTHEST);
                });
            // It lags, which shows the speed.
            EXPECT_GT(m_camera.Pos().Distance(placeOf(droneAt(TWO_SECONDS))), FARTHEST - EXACT);
        }
    }

    TEST_F(ChaseViewTest, StaysStillThroughAFlip)
    {
        constexpr double START = 30.0;
        for (const Vector3d &axis : {Vector3d::UnitY, Vector3d::UnitX})
        {
            rest({IN_THE_AIR, heading(START)}, A_SECOND);
            ASSERT_LT(apart(cameraHeading(), START), HARDLY);
            fly(
                FLIP_TIME,
                [&axis](double time) {
                    return Pose3d{IN_THE_AIR, heading(START) * turn(axis, FLIP_RATE * time)};
                },
                [this](double time) { EXPECT_LT(apart(cameraHeading(), START), HARDLY) << time; });
        }
    }

    TEST_F(ChaseViewTest, TurnsLittleInAFlipThatStartsTilted)
    {
        constexpr double LEAN_RIGHT = 15.0;
        constexpr double NOSE_DOWN = 25.0;
        struct Case
        {
            Quaterniond start;
            Vector3d axis; ///< In the frame of the drone
        };
        const std::array<Case, 3> cases{{
            {.start = turn(Vector3d::UnitX, LEAN_RIGHT), .axis = Vector3d::UnitY},
            {.start = Quaterniond::Identity, .axis = {0.0, 1.0, 0.1}},
            {.start = turn(Vector3d::UnitY, NOSE_DOWN), .axis = Vector3d::UnitX},
        }};
        for (const Case &each : cases)
        {
            restart();
            ASSERT_TRUE(draw({IN_THE_AIR, each.start}));
            const double start = cameraHeading();
            // The flip, then still.
            fly(
                FLIP_TIME + A_SECOND,
                [&each](double time) {
                    const double angle = time < FLIP_TIME ? FLIP_RATE * time : ROUND;
                    return Pose3d{IN_THE_AIR, each.start * turn(each.axis, angle)};
                },
                [this, start](double time) {
                    EXPECT_LT(apart(cameraHeading(), start), A_LITTLE) << time;
                });
        }
    }

    TEST_F(ChaseViewTest, TurnsTheShortWay)
    {
        constexpr double START = 170.0;
        rest({IN_THE_AIR, heading(START)}, A_SECOND);
        fly(
            A_SECOND,
            [](double) { return Pose3d{IN_THE_AIR, heading(-START)}; },
            // Through the half round, never through 0.
            [this](double) { EXPECT_GT(std::abs(cameraHeading()), START - 1.0); });
        EXPECT_LT(apart(cameraHeading(), -START), 1.0);
    }

    TEST_F(ChaseViewTest, StaysAboveTheDroneOnTheGround)
    {
        const Quaterniond onItsBack = turn(Vector3d::UnitX, HALF_ROUND);
        const Vector3d landed{0.0, 0.0, 0.03};
        rest({landed, onItsBack}, A_SECOND);
        EXPECT_NEAR(m_camera.Pos().Z(), landed.Z() + ABOVE, EXACT);
    }

    TEST_F(ChaseViewTest, FollowsLowerThanTheStart)
    {
        // In a hollow of a world whose ground is not flat.
        const Vector3d hollow{40.0, 10.0, -12.0};
        rest({hollow, Quaterniond::Identity}, A_SECOND);
        EXPECT_LT(m_camera.Pos().Distance(placeOf(hollow)), A_CENTIMETRE);
    }

    TEST_F(ChaseViewTest, IsThereAfterAJump)
    {
        constexpr double FAR = 2.4;
        constexpr double START = 120.0;
        const Vector3d crashed{80.0, -60.0, 0.03};
        rest({crashed, heading(START)}, A_SECOND);
        // The world is reset: the drone is back at its start.
        const Vector3d start{0.0, 0.0, 0.035};
        const Pose3d back{start, Quaterniond::Identity};

        ASSERT_TRUE(draw(back));

        EXPECT_LE(m_camera.Pos().Distance(back.Pos()), FAR);
        rest(back, TWO_SECONDS);
        EXPECT_LT(m_camera.Pos().Distance(placeOf(back.Pos())), A_CENTIMETRE);
    }

    TEST_F(ChaseViewTest, DoesNotMoveBetweenTwoPoses)
    {
        constexpr double SPEED = 10.0;
        constexpr int IMAGES = 288;
        double last = -1.0;
        for (int image = 0; image < IMAGES; ++image)
        {
            // The last pose that has come when this image is drawn.
            const double pose = std::floor(image * POSE_RATE / FAST_RATE);
            const Vector3d drone = IN_THE_AIR + (Vector3d::UnitX * SPEED * pose / POSE_RATE);

            EXPECT_EQ(draw({drone, Quaterniond::Identity}, FAST_RATE), pose > last) << image;

            last = pose;
        }
    }

    TEST_F(ChaseViewTest, GoesToItsPlaceInAPause)
    {
        constexpr double SPEED = 20.0;
        constexpr double STILL = 0.1; // The time without a new pose that makes a pause.
        constexpr double HALF_AN_IMAGE = 0.5 / FAST_RATE;
        constexpr int IMAGES = 144;
        Pose3d drone;
        fly(A_SECOND, [&drone](double time) {
            drone.Set(IN_THE_AIR + (Vector3d::UnitX * SPEED * time), Quaterniond::Identity);
            return drone;
        });
        ASSERT_GT(m_camera.Pos().Distance(placeOf(drone.Pos())), FARTHEST - EXACT);

        for (int image = 1; image <= IMAGES; ++image)
        {
            const double since = image / FAST_RATE;
            const bool hasMoved = draw(drone, FAST_RATE);
            // The image nearest to the limit may go either way.
            if (std::abs(since - STILL) > HALF_AN_IMAGE)
            {
                EXPECT_EQ(hasMoved, since > STILL) << since;
            }
        }
        EXPECT_LT(m_camera.Pos().Distance(placeOf(drone.Pos())), A_CENTIMETRE);
    }

    TEST_F(ChaseViewTest, DoesNotDependOnTheRate)
    {
        constexpr double SECONDS = 0.2;
        constexpr double A_MICROMETRE = 1e-6; // Each pose is a new one, the drone still.
        const Vector3d step{0.5, 0.0, 0.0};
        const auto cameraAfter = [this, &step](double rate) {
            restart();
            draw({IN_THE_AIR, Quaterniond::Identity}, rate);
            const int images = static_cast<int>(std::lround(SECONDS * rate));
            for (int image = 0; image < images; ++image)
            {
                const Vector3d drone = IN_THE_AIR + step + (Vector3d::UnitZ * A_MICROMETRE * image);
                EXPECT_TRUE(draw({drone, Quaterniond::Identity}, rate));
            }
            return m_camera.Pos();
        };
        const Vector3d slow = cameraAfter(30.0);
        const Vector3d fast = cameraAfter(150.0);

        EXPECT_LT(slow.Distance(fast), A_CENTIMETRE);
        // It has gone a part of the way.
        EXPECT_GT(slow.X(), placeOf(IN_THE_AIR).X() + A_CENTIMETRE);
        EXPECT_LT(slow.X(), placeOf(IN_THE_AIR + step).X() - A_CENTIMETRE);
    }

} // namespace
} // namespace quadrille::sim
