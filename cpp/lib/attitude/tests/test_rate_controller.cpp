#include "attitude/constants/control_settings.hpp"
#include "attitude/models/control_terms.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/services/rate_controller.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "made_up_drone.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <utility>

namespace quadrille::attitude
{
namespace
{

    using imu::Vector3;
    using motor::MotorThrusts;

    constexpr float DEG = std::numbers::pi_v<float> / 180.0F;

    /** @brief The precision of a demand read back from the thrusts */
    constexpr float NEAR = 1e-5F;

    /** @brief The same, after a sum of many samples */
    constexpr float NEAR_SUM = 1e-4F;

    /** @brief The same, of the integral of a sample */
    constexpr float NEAR_SAMPLE = 5e-6F;

    /** @brief What the integral takes in a sample of a rate off by 1 rad/s on each axis, that was
     *         not asked in the sample before */
    constexpr Vector3 A_SAMPLE_LATER{.x = 0.000133F, .y = 0.000164F, .z = 0.000195F};

    /** @brief A second, in samples */
    constexpr int SECOND = 1000;

    /** @brief The throttle of a test that does not say it */
    constexpr float HALF = 0.5F;

    /** @brief A rate around X only */
    constexpr Vector3 aroundX(float rate)
    {
        return {.x = rate, .y = 0.0F, .z = 0.0F};
    }

    void expectNear(const Vector3 &actual, const Vector3 &expected, float tolerance)
    {
        EXPECT_NEAR(actual.x, expected.x, tolerance);
        EXPECT_NEAR(actual.y, expected.y, tolerance);
        EXPECT_NEAR(actual.z, expected.z, tolerance);
    }

    /** @brief Whether the four thrusts are ones that motors that turn may be given */
    bool areWithinLimits(const MotorThrusts &thrusts)
    {
        const auto [least, most] = std::minmax(
            {thrusts.frontRight, thrusts.rearLeft, thrusts.frontLeft, thrusts.rearRight});
        return least >= IDLE_THRUST && most <= MOTOR_CAP;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class RateControllerTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_controller.init());
        }

        /**
         * @brief Give a sample
         * @param setpoint What is asked
         * @param rate The rate measured
         * @param span The time since the sample before
         * @return The demand, read back from the thrusts
         */
        Vector3 sample(const RateSetpoint &setpoint,
                       const Vector3 &rate = {},
                       act::os::Clock::duration span = std::chrono::milliseconds{1})
        {
            m_time += span;
            return demandOf(m_controller.update(setpoint, rate, m_time));
        }

        /** @brief Give the same sample many times, 1 ms apart, and get the last demand */
        Vector3 samples(int count, const RateSetpoint &setpoint, const Vector3 &rate = {})
        {
            Vector3 demand;
            for (int k = 0; k < count; ++k)
            {
                demand = sample(setpoint, rate);
            }
            return demand;
        }

        /** @brief Give a setpoint in a flight, and check that it asks and leaves nothing */
        void expectNothingAsked(const RateSetpoint &broken)
        {
            const RateSetpoint good{.rate = {.x = 1.0F, .y = 1.0F, .z = 1.0F}, .throttle = HALF};
            m_controller.reset();
            const Vector3 before = sample(good);
            m_time += std::chrono::milliseconds{1};

            const MotorThrusts thrusts = m_controller.update(broken, {}, m_time);

            EXPECT_FLOAT_EQ(thrusts.frontRight, IDLE_THRUST);
            EXPECT_FLOAT_EQ(thrusts.rearLeft, IDLE_THRUST);
            EXPECT_FLOAT_EQ(thrusts.frontLeft, IDLE_THRUST);
            EXPECT_FLOAT_EQ(thrusts.rearRight, IDLE_THRUST);
            // And the integral of the sample, a little held back: the setpoint asked was 0.
            expectNear(sample(good), addScaled(before, 1.0F, A_SAMPLE_LATER), NEAR_SAMPLE);
        }

        RateController m_controller{motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
        /** @brief Far from zero: the logical clock has no origin */
        act::os::Clock::time_point m_time{std::chrono::hours{1}};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the rates, the
    // durations and the demands are the cases themselves, each read where it is used

    TEST_F(RateControllerTest, ProportionalAtTheFirstSample)
    {
        expectNear(sample({.rate = {.x = 1.0F, .y = 0.0F, .z = 0.0F}, .throttle = HALF}),
                   {.x = 0.0236F, .y = 0.0F, .z = 0.0F},
                   NEAR);
        m_controller.reset();
        expectNear(sample({.rate = {.x = 0.0F, .y = 1.0F, .z = 0.0F}, .throttle = HALF}),
                   {.x = 0.0F, .y = 0.0288F, .z = 0.0F},
                   NEAR);
        m_controller.reset();
        expectNear(sample({.rate = {.x = 0.0F, .y = 0.0F, .z = 1.0F}, .throttle = HALF}),
                   {.x = 0.0F, .y = 0.0F, .z = 0.12F},
                   NEAR);
    }

    TEST_F(RateControllerTest, IntegralGrows)
    {
        const RateSetpoint setpoint{.rate = aroundX(1.0F), .throttle = HALF};
        static_cast<void>(sample(setpoint));

        EXPECT_NEAR(samples(100, setpoint).x, 0.0236F + 0.0141F, NEAR_SUM);
    }

    TEST_F(RateControllerTest, IntegralGrowsOnEachAxis)
    {
        const RateSetpoint setpoint{.rate = {.x = 0.25F, .y = 0.25F, .z = 0.25F}, .throttle = HALF};
        const Vector3 first = sample(setpoint);

        const Vector3 last = samples(SECOND, setpoint);

        expectNear({.x = last.x - first.x, .y = last.y - first.y, .z = last.z - first.z},
                   {.x = 0.03525F, .y = 0.0435F, .z = 0.05175F},
                   NEAR_SUM);
    }

    TEST_F(RateControllerTest, IntegralIsLimited)
    {
        const Vector3 demand = samples(10 * SECOND, {.rate = aroundX(2.0F), .throttle = HALF});
        EXPECT_NEAR(demand.x, 0.0472F + 0.15F, NEAR_SUM);

        m_controller.reset();
        const Vector3 opposite = samples(10 * SECOND, {.rate = aroundX(-2.0F), .throttle = HALF});
        EXPECT_NEAR(opposite.x, -0.0472F - 0.15F, NEAR_SUM);
    }

    TEST_F(RateControllerTest, DerivativeIsOnTheMeasure)
    {
        // 100 rad/s^2 on each axis alone, the rate measured being the one wanted: neither the
        // proportional nor the integral, nor the torque of a turn around several axes.
        constexpr std::array<std::pair<float Vector3::*, float>, 3> AXES{
            {{&Vector3::x, -0.033F}, {&Vector3::y, -0.040F}, {&Vector3::z, 0.0F}}};
        for (const auto &[axis, against] : AXES)
        {
            m_controller.reset();
            Vector3 demand;
            for (int k = 0; k <= 20; ++k)
            {
                Vector3 rates;
                rates.*axis = 0.1F * static_cast<float>(k);
                demand = sample({.rate = rates, .throttle = HALF}, rates);
            }
            Vector3 expected;
            expected.*axis = against;
            expectNear(demand, expected, 0.001F);
        }
    }

    TEST_F(RateControllerTest, AJumpOfTheSetpointAddsItsProportionalOnly)
    {
        static_cast<void>(samples(10, {.rate = {}, .throttle = HALF}));

        const Vector3 demand = sample({.rate = aroundX(1.0F), .throttle = HALF});

        EXPECT_NEAR(demand.x, 0.0236F, 1e-6F);
    }

    TEST_F(RateControllerTest, TheIntegralTurnsInAYaw)
    {
        static_cast<void>(samples(501, {.rate = aroundX(1.0F), .throttle = HALF}));

        // A quarter turn to the left, as asked: what was in front is now on the right.
        const Vector3 left{.x = 0.0F, .y = 0.0F, .z = std::numbers::pi_v<float> / 2.0F};
        expectNear(samples(SECOND, {.rate = left, .throttle = HALF}, left),
                   {.x = 0.0F, .y = -0.0705F, .z = 0.0F},
                   5e-4F);
    }

    TEST_F(RateControllerTest, ARollAndAPitchLeaveTheIntegral)
    {
        constexpr float QUARTER = std::numbers::pi_v<float> / 2.0F; // In a second
        const Vector3 pitch{.x = 0.0F, .y = 1.0F, .z = 0.0F};
        const Vector3 quarterPitch{.x = 0.0F, .y = QUARTER, .z = 0.0F};
        static_cast<void>(samples(501, {.rate = pitch, .throttle = HALF}));

        expectNear(samples(SECOND, {.rate = aroundX(QUARTER), .throttle = HALF}, aroundX(QUARTER)),
                   {.x = 0.0F, .y = 0.087F, .z = 0.0F},
                   5e-4F);

        m_controller.reset();
        static_cast<void>(samples(501, {.rate = aroundX(1.0F), .throttle = HALF}));

        expectNear(samples(SECOND, {.rate = quarterPitch, .throttle = HALF}, quarterPitch),
                   {.x = 0.0705F, .y = 0.0F, .z = 0.0F},
                   5e-4F);
    }

    TEST_F(RateControllerTest, TheIntegralIsHeldBackInAFastMove)
    {
        // The drone still for 35 ms, while the setpoint filtered is far behind: the proportional
        // alone.
        constexpr std::array<std::pair<Vector3, Vector3>, 3> MOVES{
            {{{.x = 10.0F, .y = 0.0F, .z = 0.0F}, {.x = 0.236F, .y = 0.0F, .z = 0.0F}},
             {{.x = 0.0F, .y = 10.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.288F, .z = 0.0F}},
             {{.x = 0.0F, .y = 0.0F, .z = 4.0F}, {.x = 0.0F, .y = 0.0F, .z = 0.48F}}}};
        for (const auto &[rate, expected] : MOVES)
        {
            m_controller.reset();
            static_cast<void>(samples(10, {.rate = {}, .throttle = HALF}));

            expectNear(samples(35, {.rate = rate, .throttle = HALF}), expected, NEAR);
        }
    }

    TEST_F(RateControllerTest, AStickThatMovesHalfAsFastGivesHalf)
    {
        // The setpoint filtered is 0.35 rad/s behind a setpoint that climbs so: half of FAST_MOVE.
        constexpr float CLIMB = 15.394F; // rad/s^2
        constexpr float ERROR = 0.1F;    // rad/s
        const auto climb = [this](int from, int to) {
            Vector3 demand;
            for (int k = from; k < to; ++k)
            {
                const float rate = CLIMB * static_cast<float>(k) / static_cast<float>(SECOND);
                demand = sample({.rate = aroundX(rate + ERROR), .throttle = HALF}, aroundX(rate));
            }
            return demand.x;
        };

        const float before = climb(0, SECOND);

        EXPECT_NEAR(climb(SECOND, 2 * SECOND) - before, 0.00705F, 0.0005F);
    }

    TEST_F(RateControllerTest, ASpinAsksForItsOwnTorque)
    {
        constexpr std::array<std::pair<Vector3, Vector3>, 3> SPINS{
            {{{.x = 10.0F, .y = 0.0F, .z = 10.0F}, {.x = 0.0F, .y = -0.0472F, .z = 0.0F}},
             {{.x = 0.0F, .y = 10.0F, .z = 10.0F}, {.x = 0.0367F, .y = 0.0F, .z = 0.0F}},
             {{.x = 10.0F, .y = 10.0F, .z = 0.0F}, {.x = 0.0F, .y = 0.0F, .z = 0.0641F}}}};
        for (const auto &[rate, expected] : SPINS)
        {
            m_controller.reset();

            expectNear(sample({.rate = rate, .throttle = HALF}, rate), expected, NEAR);
        }
    }

    TEST_F(RateControllerTest, TheThrottleAloneMakesTheTakeOff)
    {
        EXPECT_FALSE(m_controller.hasTakenOff());

        // At the throttle of the take-off, a yaw makes two motors push far more.
        const Vector3 yaw{.x = 0.0F, .y = 0.0F, .z = 1.0F};
        static_cast<void>(samples(10, {.rate = yaw, .throttle = TAKE_OFF_THROTTLE}));
        EXPECT_FALSE(m_controller.hasTakenOff());

        static_cast<void>(samples(1, {.rate = {}, .throttle = TAKE_OFF_THROTTLE + 0.01F}));
        EXPECT_TRUE(m_controller.hasTakenOff());
        static_cast<void>(samples(10, {.rate = {}, .throttle = 0.0F}));
        EXPECT_TRUE(m_controller.hasTakenOff());

        m_controller.reset();
        EXPECT_FALSE(m_controller.hasTakenOff());
    }

    TEST_F(RateControllerTest, IntegralWaitsForTheTakeOff)
    {
        const Vector3 wanted = aroundX(1.0F);
        EXPECT_NEAR(samples(SECOND, {.rate = wanted, .throttle = 0.05F}).x, 0.0236F, NEAR);

        EXPECT_NEAR(samples(100, {.rate = wanted, .throttle = 0.2F}).x,
                    0.0236F + 0.0141F,
                    NEAR_SUM);

        EXPECT_NEAR(samples(100, {.rate = wanted, .throttle = 0.0F}).x,
                    0.0236F + 0.0282F,
                    NEAR_SUM);
    }

    TEST_F(RateControllerTest, IntegralFadesOnceMaybeLanded)
    {
        const RateSetpoint setpoint{.rate = {.x = 0.5F, .y = 0.5F, .z = 0.5F}, .throttle = HALF};
        const auto landed = [this, &setpoint](int count) {
            Vector3 demand;
            for (int k = 0; k < count; ++k)
            {
                m_time += std::chrono::milliseconds{1};
                demand = demandOf(m_controller.update(setpoint, {}, m_time, true));
            }
            return demand;
        };
        const Vector3 proportional{.x = 0.5F * PROPORTIONAL_GAINS.x,
                                   .y = 0.5F * PROPORTIONAL_GAINS.y,
                                   .z = 0.5F * PROPORTIONAL_GAINS.z};
        const Vector3 grown = addScaled(samples(500, setpoint), -1.0F, proportional);
        ASSERT_GT(grown.x, 0.02F);

        // The time constant is of half a second: 37 % is left after it, then nothing.
        expectNear(landed(500), addScaled(proportional, 0.368F, grown), 1e-3F);
        expectNear(landed(4000), proportional, 1e-3F);

        // Back in flight, it grows again.
        EXPECT_GT(samples(500, setpoint).x, proportional.x + 0.02F);
    }

    TEST_F(RateControllerTest, IntegralIsHeldWhenReduced)
    {
        // Half of what is between the idle and the cap, for a demand of 0.944.
        EXPECT_NEAR(samples(SECOND, {.rate = aroundX(40.0F), .throttle = HALF}).x, 0.495F, NEAR);

        EXPECT_LT(std::fabs(sample({.rate = {}, .throttle = HALF}).x), 0.001F);
    }

    TEST_F(RateControllerTest, ALongGapCountsForTenMs)
    {
        const RateSetpoint setpoint{.rate = aroundX(1.0F), .throttle = HALF};
        const float first = sample(setpoint).x;

        const float second = sample(setpoint, {}, std::chrono::seconds{1}).x;

        EXPECT_NEAR(second - first, 0.00141F, 1e-6F);
    }

    TEST_F(RateControllerTest, ASampleNotLaterCountsForNoTime)
    {
        // The rate climbs, one unit under the one wanted: the integral and the derivative are
        // there.
        float rate = 0.0F;
        float before = 0.0F;
        for (int k = 0; k < 20; ++k)
        {
            rate += 0.1F;
            before = sample({.rate = aroundX(rate + 1.0F), .throttle = HALF}, aroundX(rate)).x;
        }

        // At the same time, then earlier, the rate having jumped: the same error, nothing moves.
        for (const auto span : {std::chrono::milliseconds{0}, std::chrono::milliseconds{-5}})
        {
            rate += 3.0F;
            const Vector3 demand =
                sample({.rate = aroundX(rate + 1.0F), .throttle = HALF}, aroundX(rate), span);
            EXPECT_NEAR(demand.x, before, NEAR) << span.count() << " ms";
        }

        // The time goes on from there: once the setpoint has settled, the integral of a sample is
        // that of its span.
        const RateSetpoint still{.rate = aroundX(rate + 1.0F), .throttle = HALF};
        static_cast<void>(samples(500, still, aroundX(rate)));
        const float next = samples(100, still, aroundX(rate)).x;
        EXPECT_NEAR(samples(100, still, aroundX(rate)).x - next, 0.0141F, NEAR_SUM);
    }

    TEST_F(RateControllerTest, TellsTheTermsOfItsDemand)
    {
        // A roll that speeds up, behind the rate wanted: the three terms are there, and no torque
        // of a turn around several axes.
        Vector3 demand;
        float rate = 0.0F;
        for (int k = 0; k < 100; ++k)
        {
            rate = 0.01F * static_cast<float>(k);
            demand = sample({.rate = aroundX(1.5F), .throttle = HALF}, aroundX(rate));
        }

        const ControlTerms &terms = m_controller.terms();
        EXPECT_NEAR(terms.proportional.x, 0.0236F * (1.5F - rate), NEAR);
        EXPECT_GT(terms.integral.x, 0.005F);
        // Against the 10 rad/s^2 of the roll.
        EXPECT_NEAR(terms.derivative.x, -0.0033F, NEAR_SUM);
        EXPECT_NEAR(terms.proportional.x + terms.integral.x + terms.derivative.x, demand.x, NEAR);
    }

    TEST_F(RateControllerTest, ResetForgetsTheTerms)
    {
        static_cast<void>(samples(10, {.rate = aroundX(1.0F), .throttle = HALF}, aroundX(0.5F)));

        m_controller.reset();

        expectNear(m_controller.terms().proportional, {}, 0.0F);
        expectNear(m_controller.terms().integral, {}, 0.0F);
        expectNear(m_controller.terms().derivative, {}, 0.0F);
    }

    TEST_F(RateControllerTest, ResetForgets)
    {
        const RateSetpoint setpoint{.rate = aroundX(1.0F), .throttle = HALF};
        static_cast<void>(samples(101, setpoint));

        m_controller.reset();

        EXPECT_NEAR(sample(setpoint).x, 0.0236F, NEAR);
    }

    TEST_F(RateControllerTest, ResetForgetsTheWholeFlight)
    {
        const Vector3 fast = aroundX(10.0F);
        // A flight whose last sample has a derivative, and a demand that does not fit.
        static_cast<void>(samples(10, {.rate = fast, .throttle = HALF}));
        static_cast<void>(sample({.rate = aroundX(60.0F), .throttle = HALF}, fast));

        m_controller.reset();

        // Neither the derivative, nor the rate before; then, on the ground, no integral.
        const Vector3 wanted = aroundX(1.0F);
        EXPECT_NEAR(samples(100, {.rate = wanted, .throttle = 0.05F}).x, 0.0236F, NEAR);
        // The demand before the reset does not hold the integral of the first span.
        m_controller.reset();
        static_cast<void>(sample({.rate = wanted, .throttle = HALF}));
        EXPECT_NEAR(sample({.rate = wanted, .throttle = HALF}).x, 0.0236F + 0.000141F, 1e-6F);
    }

    TEST_F(RateControllerTest, ASetpointThatIsNotFiniteAsksForNothing)
    {
        constexpr std::array<float, 3> BROKEN{std::numeric_limits<float>::quiet_NaN(),
                                              std::numeric_limits<float>::infinity(),
                                              -std::numeric_limits<float>::infinity()};
        for (const float broken : BROKEN)
        {
            expectNothingAsked({.rate = aroundX(broken), .throttle = HALF});
            expectNothingAsked({.rate = {.x = 0.0F, .y = broken, .z = 0.0F}, .throttle = HALF});
            expectNothingAsked({.rate = {.x = 0.0F, .y = 0.0F, .z = broken}, .throttle = HALF});
            expectNothingAsked({.rate = aroundX(1.0F), .throttle = broken});
        }
    }

    /** @brief How a rate asked at once is reached; the shares are of the rate asked */
    struct Response
    {
        int samplesTo90{0};     ///< The samples until 90 % of it, 0 when it is never reached
        float overshoot{0};     ///< The share the rate goes over it by
        float errorAtTheEnd{0}; ///< The share the rate is off by, 1 s after
    };

    /**
     * @brief Ask a rate of a drone in the air, around one axis
     * @param axis The component of the rate
     * @param rate The rate asked, in rad/s
     * @param throttle The throttle, held from 0.2 s before
     * @param delay The delay of the drone, in samples
     */
    Response respond(float Vector3::*axis, float rate, float throttle, std::size_t delay)
    {
        RateController controller{motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
        EXPECT_TRUE(controller.init());
        MadeUpDrone drone(controller, delay);
        drone.run(SECOND / 5, {.rate = {}, .throttle = 0.14F});
        drone.run(SECOND / 5, {.rate = {}, .throttle = throttle});

        RateSetpoint setpoint{.rate = {}, .throttle = throttle};
        setpoint.rate.*axis = rate;
        Response response;
        for (int k = 1; k <= SECOND; ++k)
        {
            drone.step(setpoint);
            const float share = drone.rate().*axis / rate;
            if (response.samplesTo90 == 0 && share >= 0.9F)
            {
                response.samplesTo90 = k;
            }
            response.overshoot = std::max(response.overshoot, share - 1.0F);
            response.errorAtTheEnd = std::fabs(share - 1.0F);
        }
        return response;
    }

    /**
     * @brief Ask a rate of drones in the air, late by 1 and by 10 samples, with the throttle that
     *        hovers and with none, and check how each reaches it
     * @param axis The component of the rate
     * @param rate The rate asked, in rad/s
     * @param mostSamples The most samples until 90 % of it
     * @param mostError The most share it is off by, 1 s after
     */
    void expectReached(float Vector3::*axis, float rate, int mostSamples, float mostError)
    {
        for (const auto &[delay, throttle] : std::array<std::pair<std::size_t, float>, 4>{
                 {{1, 0.14F}, {1, 0.0F}, {10, 0.14F}, {10, 0.0F}}})
        {
            const Response response = respond(axis, rate, throttle, delay);

            const testing::Message about = testing::Message()
                                           << "delay " << delay << ", throttle " << throttle;
            EXPECT_GT(response.samplesTo90, 0) << about;
            EXPECT_LE(response.samplesTo90, mostSamples) << about;
            EXPECT_LT(response.overshoot, 0.25F) << about;
            EXPECT_LT(response.errorAtTheEnd, mostError) << about;
        }
    }

    TEST(RateLoopTest, TheRollReachesItsRate)
    {
        expectReached(&Vector3::x, 670.0F * DEG, 100, 0.03F);
    }

    TEST(RateLoopTest, ThePitchReachesItsRate)
    {
        expectReached(&Vector3::y, 670.0F * DEG, 100, 0.03F);
    }

    TEST(RateLoopTest, TheYawReachesItsRate)
    {
        expectReached(&Vector3::z, 200.0F * DEG, 200, 0.05F);
    }

    TEST(RateLoopTest, TurnsAroundTwoAxesAtOnce)
    {
        constexpr float RATE = 440.0F * DEG;
        RateController controller{motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
        ASSERT_TRUE(controller.init());
        MadeUpDrone drone(controller, 10);
        drone.yawFriction = 0.0F; // The torque of the spin alone.
        drone.run(SECOND / 5, {.rate = {}, .throttle = 0.14F});

        drone.run(SECOND, {.rate = {.x = RATE, .y = 0.0F, .z = RATE}, .throttle = 0.14F});

        EXPECT_NEAR(drone.rate().x, RATE, 0.03F * RATE);
        EXPECT_NEAR(drone.rate().y, 0.0F, 5.0F * DEG);
        EXPECT_NEAR(drone.rate().z, RATE, 0.03F * RATE);
    }

    TEST(RateLoopTest, AYawInARollKeepsThePitch)
    {
        // What the integral holds against the friction of the yaw is not carried onto the pitch.
        constexpr float RATE = 200.0F * DEG;
        RateController controller{motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
        ASSERT_TRUE(controller.init());
        MadeUpDrone drone(controller, 10);
        drone.run(SECOND / 5, {.rate = {}, .throttle = 0.14F});

        drone.run(SECOND, {.rate = {.x = RATE, .y = 0.0F, .z = RATE}, .throttle = 0.14F});

        EXPECT_NEAR(drone.rate().x, RATE, 1.0F * DEG);
        EXPECT_NEAR(drone.rate().y, 0.0F, 1.0F * DEG);
        EXPECT_NEAR(drone.rate().z, RATE, 0.03F * RATE);
    }

    /** @brief Hold the three sticks at their ends and the throttle at 1, for 2 s */
    void expectFullSticksFollowed(std::size_t delay)
    {
        constexpr float FULL = 670.0F * DEG;
        RateController controller{motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
        ASSERT_TRUE(controller.init());
        MadeUpDrone drone(controller, delay);
        drone.run(SECOND / 5, {.rate = {}, .throttle = 0.14F});

        int outOfLimits = 0;
        int wrongWay = 0;
        for (int k = 0; k < 2 * SECOND; ++k)
        {
            drone.step({.rate = {.x = FULL, .y = -FULL, .z = FULL}, .throttle = 1.0F});
            const Vector3 rate = drone.rate();
            outOfLimits += areWithinLimits(drone.thrusts()) ? 0 : 1;
            wrongWay += rate.x >= 0.0F && rate.y <= 0.0F && rate.z >= 0.0F ? 0 : 1;
        }

        EXPECT_EQ(outOfLimits, 0);
        EXPECT_EQ(wrongWay, 0);
        expectNear(drone.rate(), {.x = FULL, .y = -FULL, .z = FULL}, 0.1F * FULL);
    }

    TEST(RateLoopTest, FullSticksAtFullThrottle)
    {
        expectFullSticksFollowed(1);
        expectFullSticksFollowed(10);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
