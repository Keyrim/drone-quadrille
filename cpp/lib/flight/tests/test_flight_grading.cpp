#include "flight/utilities/setpoint_of.hpp"
#include "flight_grading.hpp"
#include "flight_record.hpp"
#include "imu/models/vector3.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "scripted_flight.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>

namespace quadrille::flight
{
namespace
{

    using imu::Vector3;
    using std::chrono::milliseconds;
    using Time = act::os::Clock::time_point;

    constexpr float DEG = std::numbers::pi_v<float> / 180.0F;

    /** @brief The start of the phase tested, far from zero: the logical clock has no origin */
    constexpr Time START{std::chrono::hours{1}};

    /** @brief The length of the phase tested */
    constexpr milliseconds LENGTH{400};

    /** @brief The phase tested, after another one */
    constexpr std::size_t PHASE = 1;

    /** @brief A turn from rest, around X */
    constexpr ScriptedTurn FROM_REST{.axis = &Vector3::x, .before = 0.0F, .asked = 200.0F};

    /** @brief The rotors at a speed */
    constexpr MotorSpeeds speedsOf(double speed)
    {
        return {speed, speed, speed, speed};
    }

    /** @brief A flight whose phase tested starts at START, with a phase before it */
    FlightRecord emptyRecord()
    {
        FlightRecord record;
        record.phases = {START - LENGTH, START, START + LENGTH};
        return record;
    }

    /**
     * @brief A flight with a sample each millisecond, over the phases before and after too
     * @param rateAt The rate, in degrees/s, a number of milliseconds after the start of the phase
     */
    FlightRecord recordOfRates(const std::function<Vector3(int)> &rateAt)
    {
        FlightRecord record = emptyRecord();
        for (int ms = -static_cast<int>(LENGTH.count()); ms < 2 * LENGTH.count(); ++ms)
        {
            const Vector3 rate = rateAt(ms);
            record.rates.push_back(
                {.time = START + milliseconds{ms},
                 .value = {.x = rate.x * DEG, .y = rate.y * DEG, .z = rate.z * DEG}});
        }
        return record;
    }

    /** @brief A rate that climbs to one, then stays there, in degrees/s */
    float climbTo(float rate, int reached, int ms)
    {
        return rate * static_cast<float>(std::clamp(ms, 0, reached)) / static_cast<float>(reached);
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times and
    // the rates are the cases themselves, each read where it is used

    TEST(FlightGradingTest, ATurnReachedInTimeIsRight)
    {
        const RatesGrade grade =
            gradeRates(recordOfRates([](int ms) { return Vector3{.x = climbTo(200.0F, 99, ms)}; }),
                       PHASE,
                       FROM_REST);

        // 180 degrees/s are passed after 89.1 ms.
        EXPECT_EQ(grade.reachedAfter, milliseconds{90});
        EXPECT_NEAR(grade.overshoot, 0.0F, 0.001F);
        EXPECT_NEAR(grade.mostOther, 0.0F, 0.001F);
        EXPECT_TRUE(grade.isRight);
    }

    TEST(FlightGradingTest, ATurnReachedLateIsWrong)
    {
        // 90 % after 108 ms.
        const FlightRecord record =
            recordOfRates([](int ms) { return Vector3{.x = climbTo(200.0F, 120, ms)}; });

        const RatesGrade grade = gradeRates(record, PHASE, FROM_REST);

        EXPECT_TRUE(grade.reachedAfter.has_value());
        EXPECT_FALSE(grade.isRight);
    }

    TEST(FlightGradingTest, TheYawHasLonger)
    {
        const ScriptedTurn turn{.axis = &Vector3::z, .before = 0.0F, .asked = -200.0F};

        // 90 % after 225 ms, then after 270 ms.
        EXPECT_TRUE(gradeRates(recordOfRates(
                                   [](int ms) { return Vector3{.z = climbTo(-200.0F, 250, ms)}; }),
                               PHASE,
                               turn)
                        .isRight);
        EXPECT_FALSE(gradeRates(recordOfRates(
                                    [](int ms) { return Vector3{.z = climbTo(-200.0F, 300, ms)}; }),
                                PHASE,
                                turn)
                         .isRight);
    }

    TEST(FlightGradingTest, ATurnTheOtherWayIsWrong)
    {
        const RatesGrade grade =
            gradeRates(recordOfRates([](int ms) { return Vector3{.x = climbTo(-200.0F, 50, ms)}; }),
                       PHASE,
                       FROM_REST);

        EXPECT_FALSE(grade.reachedAfter.has_value());
        EXPECT_FALSE(grade.isRight);
    }

    TEST(FlightGradingTest, ATurnThatDoesNotLastIsWrong)
    {
        // One sample at 185 degrees/s, nothing before nor after.
        const RatesGrade grade =
            gradeRates(recordOfRates([](int ms) { return Vector3{.x = ms == 60 ? 185.0F : 0.0F}; }),
                       PHASE,
                       FROM_REST);

        EXPECT_FALSE(grade.reachedAfter.has_value());
        EXPECT_FALSE(grade.isRight);
    }

    TEST(FlightGradingTest, AReleaseThatTurnsAgainIsWrong)
    {
        const ScriptedTurn release{.axis = &Vector3::x, .before = 200.0F, .asked = 0.0F};
        // Still after 60 ms, then at 150 degrees/s the same way from 200 ms on.
        const RatesGrade grade = gradeRates(
            recordOfRates([](int ms) {
                return Vector3{.x = ms < 200 ? 200.0F - climbTo(200.0F, 60, ms) : 150.0F};
            }),
            PHASE,
            release);

        EXPECT_FALSE(grade.reachedAfter.has_value());
        EXPECT_FALSE(grade.isRight);
    }

    TEST(FlightGradingTest, ATurnIsTimedFromWhenItIsHeld)
    {
        // There after 50 ms, but under 90 % for one sample: in time, then late.
        for (const int dip : {80, 120})
        {
            const RatesGrade grade =
                gradeRates(recordOfRates([dip](int ms) {
                               return Vector3{.x = ms == dip ? 170.0F : climbTo(200.0F, 50, ms)};
                           }),
                           PHASE,
                           FROM_REST);

            EXPECT_EQ(grade.reachedAfter, milliseconds{dip + 1});
            EXPECT_EQ(grade.isRight, dip < 100) << dip;
        }
    }

    TEST(FlightGradingTest, AnOvershootIsAShareOfTheWay)
    {
        // 20 % over at the peak, then 30 %.
        for (const float peak : {240.0F, 260.0F})
        {
            const RatesGrade grade =
                gradeRates(recordOfRates([peak](int ms) {
                               return Vector3{.x = ms == 80 ? peak : climbTo(200.0F, 50, ms)};
                           }),
                           PHASE,
                           FROM_REST);

            EXPECT_NEAR(grade.overshoot, (peak - 200.0F) / 200.0F, 0.001F);
            EXPECT_EQ(grade.isRight, peak < 250.0F) << peak;
        }
    }

    TEST(FlightGradingTest, AReleaseIsATurnBackToNothing)
    {
        const ScriptedTurn release{.axis = &Vector3::x, .before = -200.0F, .asked = 0.0F};
        // Under 20 degrees/s after 90 ms, then 30 the other way: 15 %, then 60: 30 %.
        for (const float past : {30.0F, 60.0F})
        {
            const RatesGrade grade = gradeRates(
                recordOfRates([past](int ms) {
                    return Vector3{.x = ms == 200 ? past : -200.0F + climbTo(200.0F, 100, ms)};
                }),
                PHASE,
                release);

            ASSERT_TRUE(grade.reachedAfter.has_value());
            EXPECT_NEAR(grade.overshoot, past / 200.0F, 0.001F);
            EXPECT_EQ(grade.isRight, past < 50.0F) << past;
        }
    }

    TEST(FlightGradingTest, AnotherAxisThatTurnsIsWrong)
    {
        for (const float other : {-29.0F, -31.0F})
        {
            const RatesGrade grade = gradeRates(recordOfRates([other](int ms) {
                                                    return Vector3{.x = climbTo(200.0F, 50, ms),
                                                                   .z = ms == 300 ? other : 0.0F};
                                                }),
                                                PHASE,
                                                FROM_REST);

            EXPECT_NEAR(grade.mostOther, std::fabs(other), 0.001F);
            EXPECT_EQ(grade.isRight, other > -30.0F) << other;
        }
    }

    TEST(FlightGradingTest, WithNoTurnTheThreeAxesStayStill)
    {
        EXPECT_TRUE(
            gradeRates(recordOfRates([](int /*ms*/) { return Vector3{.x = 5.0F, .y = -5.0F}; }),
                       PHASE,
                       std::nullopt)
                .isRight);
        EXPECT_FALSE(gradeRates(recordOfRates([](int /*ms*/) { return Vector3{.y = -35.0F}; }),
                                PHASE,
                                std::nullopt)
                         .isRight);
    }

    TEST(FlightGradingTest, ARateThatIsNotANumberIsWrong)
    {
        constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();

        EXPECT_FALSE(
            gradeRates(recordOfRates([](int /*ms*/) {
                           return Vector3{.x = NOT_A_NUMBER, .y = NOT_A_NUMBER, .z = NOT_A_NUMBER};
                       }),
                       PHASE,
                       std::nullopt)
                .isRight);
        // One sample alone, around another axis, then around the one that turns, while it does.
        EXPECT_FALSE(gradeRates(recordOfRates([](int ms) {
                                    return Vector3{.x = climbTo(200.0F, 50, ms),
                                                   .y = ms == 300 ? NOT_A_NUMBER : 0.0F};
                                }),
                                PHASE,
                                FROM_REST)
                         .isRight);
        EXPECT_FALSE(gradeRates(recordOfRates([](int ms) {
                                    return Vector3{.x = ms == 20 ? NOT_A_NUMBER
                                                                 : climbTo(200.0F, 50, ms)};
                                }),
                                PHASE,
                                FROM_REST)
                         .isRight);
    }

    TEST(FlightGradingTest, TheOtherPhasesDoNotCount)
    {
        // Too fast just before the phase, and just after.
        const FlightRecord record = recordOfRates(
            [](int ms) { return Vector3{.y = ms == -1 || ms == 400 ? 500.0F : 0.0F}; });

        EXPECT_TRUE(gradeRates(record, PHASE, std::nullopt).isRight);
    }

    TEST(FlightGradingTest, NothingSeenIsWrong)
    {
        const FlightRecord record = emptyRecord();

        EXPECT_FALSE(gradeRates(record, PHASE, FROM_REST).isRight);
        EXPECT_FALSE(gradeRates(record, PHASE, std::nullopt).isRight);
        EXPECT_FALSE(gradeIdle(record, PHASE).isRight);
        EXPECT_FALSE(gradeClimb(record, PHASE).isRight);
        EXPECT_FALSE(gradeLowest(record, PHASE - 1, PHASE).isRight);
        EXPECT_FALSE(gradeHover(record, PHASE).isRight);
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);
    }

    TEST(FlightGradingTest, TheIdleIsCheckedOnceTheRotorsHadTheTime)
    {
        FlightRecord record = emptyRecord();
        record.rotors = {{.time = START + milliseconds{10}, .value = speedsOf(100.0)},
                         {.time = START + milliseconds{250}, .value = speedsOf(300.0)},
                         {.time = START + milliseconds{450}, .value = speedsOf(1000.0)}};
        EXPECT_TRUE(gradeIdle(record, PHASE).isRight);

        // One rotor, at 21 % under.
        record.rotors.push_back(record.rotors.back());
        record.rotors[2] = {.time = START + milliseconds{300},
                            .value = {290.0, 290.0, 221.0, 290.0}};
        const IdleGrade grade = gradeIdle(record, PHASE);
        EXPECT_DOUBLE_EQ(grade.furthest[0], 300.0);
        EXPECT_DOUBLE_EQ(grade.furthest[2], 221.0);
        EXPECT_FALSE(grade.isRight);
    }

    TEST(FlightGradingTest, AnIdleThatIsNotANumberIsWrong)
    {
        constexpr double NOT_A_NUMBER = std::numeric_limits<double>::quiet_NaN();
        FlightRecord record = emptyRecord();
        record.rotors = {{.time = START + milliseconds{250}, .value = speedsOf(NOT_A_NUMBER)}};
        EXPECT_FALSE(gradeIdle(record, PHASE).isRight);

        // One rotor, in one sample, the others at the idle.
        record.rotors = {
            {.time = START + milliseconds{250}, .value = speedsOf(290.0)},
            {.time = START + milliseconds{251}, .value = {290.0, NOT_A_NUMBER, 290.0, 290.0}},
            {.time = START + milliseconds{252}, .value = speedsOf(290.0)}};
        EXPECT_FALSE(gradeIdle(record, PHASE).isRight);
    }

    TEST(FlightGradingTest, TheClimbIsTheHeightAtItsEnd)
    {
        FlightRecord record = emptyRecord();
        record.positions = {{.time = START + milliseconds{390}, .value = {.z = 2.0}},
                            {.time = START + milliseconds{405}, .value = {.z = 3.5}},
                            {.time = START + milliseconds{420}, .value = {.z = 9.0}}};
        const HeightGrade grade = gradeClimb(record, PHASE);
        EXPECT_DOUBLE_EQ(grade.height.value_or(0.0), 3.5);
        EXPECT_TRUE(grade.isRight);

        record.positions[1].value.z = 3.0;
        EXPECT_FALSE(gradeClimb(record, PHASE).isRight);
    }

    TEST(FlightGradingTest, TheLowestHeightIsTheOneBetweenTheTwoPhases)
    {
        // Low before the end of the first phase, and once the second one started.
        FlightRecord record = emptyRecord();
        record.positions = {{.time = START - milliseconds{1}, .value = {.z = 1.0}},
                            {.time = START, .value = {.z = 8.0}},
                            {.time = START + milliseconds{200}, .value = {.z = 3.5}},
                            {.time = START + milliseconds{390}, .value = {.z = 6.0}},
                            {.time = START + LENGTH, .value = {.z = 2.0}}};
        const HeightGrade grade = gradeLowest(record, PHASE - 1, PHASE + 1);
        EXPECT_DOUBLE_EQ(grade.height.value_or(0.0), 3.5);
        EXPECT_TRUE(grade.isRight);

        record.positions[2].value.z = 3.0;
        EXPECT_FALSE(gradeLowest(record, PHASE - 1, PHASE + 1).isRight);

        record.positions[2].value.z = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(gradeLowest(record, PHASE - 1, PHASE + 1).isRight);
    }

    /** @brief A flight whose drone moves at a speed, in m/s, around the end of the phase */
    FlightRecord recordOfSpeed(const Position &speed)
    {
        constexpr double SECONDS = 0.016;
        FlightRecord record = emptyRecord();
        // Far away, then two positions around the end of the phase, then far away again.
        record.positions = {
            {.time = START + milliseconds{376}, .value = {.x = -50.0, .y = 0.0, .z = 90.0}},
            {.time = START + milliseconds{392}, .value = {.x = 5.0, .y = 4.0, .z = 20.0}},
            {.time = START + milliseconds{408},
             .value = {.x = 5.0 + (speed.x * SECONDS),
                       .y = 4.0 + (speed.y * SECONDS),
                       .z = 20.0 + (speed.z * SECONDS)}},
            {.time = START + milliseconds{424}, .value = {.x = 50.0, .y = 0.0, .z = 90.0}}};
        return record;
    }

    TEST(FlightGradingTest, AHoverIsASpeedUnderThreeInAnyDirection)
    {
        for (const Position &speed : {Position{.x = -2.9}, Position{.y = 2.9}, Position{.z = -2.9}})
        {
            const HoverGrade grade = gradeHover(recordOfSpeed(speed), PHASE);
            EXPECT_NEAR(grade.speed.value_or(0.0), 2.9, 0.001);
            EXPECT_TRUE(grade.isRight);
        }
        for (const Position &speed : {Position{.x = -3.1},
                                      Position{.y = 3.1},
                                      Position{.z = -3.1},
                                      Position{.x = 2.0, .y = 2.0, .z = 2.0}})
        {
            EXPECT_FALSE(gradeHover(recordOfSpeed(speed), PHASE).isRight);
        }
    }

    TEST(FlightGradingTest, AHoverNeedsAPositionOnEachSide)
    {
        FlightRecord record = recordOfSpeed({});
        record.positions.resize(2);
        EXPECT_FALSE(gradeHover(record, PHASE).speed.has_value());
        EXPECT_FALSE(gradeHover(record, PHASE).isRight);

        record = recordOfSpeed({});
        record.positions.erase(record.positions.begin(), record.positions.begin() + 2);
        EXPECT_FALSE(gradeHover(record, PHASE).speed.has_value());
        EXPECT_FALSE(gradeHover(record, PHASE).isRight);
    }

    /** @brief A flight whose commands, then rotors, stop some time after the start of the phase */
    FlightRecord recordOfCut(milliseconds commandsAfter, milliseconds rotorsAfter)
    {
        FlightRecord record = emptyRecord();
        for (milliseconds after{-10}; after < LENGTH; ++after)
        {
            record.commands.push_back(
                {.time = START + after, .value = speedsOf(after < commandsAfter ? 1000.0 : 0.0)});
            record.rotors.push_back(
                {.time = START + after, .value = speedsOf(after < rotorsAfter ? 1.5 : 0.5)});
        }
        return record;
    }

    TEST(FlightGradingTest, ACutInTimeIsRight)
    {
        const CutGrade grade = gradeCut(recordOfCut(milliseconds{40}, milliseconds{300}), PHASE);

        EXPECT_EQ(grade.commandsAfter, milliseconds{40});
        EXPECT_EQ(grade.rotorsAfter, milliseconds{260});
        EXPECT_TRUE(grade.isRight);
    }

    TEST(FlightGradingTest, ALateCutIsWrong)
    {
        EXPECT_TRUE(gradeCut(recordOfCut(milliseconds{100}, milliseconds{390}), PHASE).isRight);
        EXPECT_FALSE(gradeCut(recordOfCut(milliseconds{101}, milliseconds{390}), PHASE).isRight);
        EXPECT_TRUE(gradeCut(recordOfCut(milliseconds{10}, milliseconds{310}), PHASE).isRight);
        EXPECT_FALSE(gradeCut(recordOfCut(milliseconds{10}, milliseconds{311}), PHASE).isRight);
    }

    TEST(FlightGradingTest, ACutOfMotorsAlreadyStoppedIsWrong)
    {
        // Stopped since long before the arm switch is off.
        EXPECT_FALSE(gradeCut(recordOfCut(milliseconds{-300}, milliseconds{-300}), PHASE).isRight);

        // One motor alone: by its last command before the switch, then by the speed of its rotor.
        FlightRecord record = recordOfCut(milliseconds{40}, milliseconds{200});
        record.commands[9].value[2] = 0.0;
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);

        record = recordOfCut(milliseconds{40}, milliseconds{200});
        record.rotors[9].value[2] = 0.5;
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);
    }

    TEST(FlightGradingTest, ACutWithNothingSeenBeforeIsWrong)
    {
        FlightRecord record = recordOfCut(milliseconds{40}, milliseconds{200});
        record.commands.erase(record.commands.begin(), record.commands.begin() + 10);
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);

        record = recordOfCut(milliseconds{40}, milliseconds{200});
        record.rotors.erase(record.rotors.begin(), record.rotors.begin() + 10);
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);
    }

    TEST(FlightGradingTest, ACutThatDoesNotLastIsWrong)
    {
        FlightRecord record = recordOfCut(milliseconds{40}, milliseconds{200});
        // One command alone, for one motor, long after.
        record.commands.back().value[3] = 28.0;
        EXPECT_FALSE(gradeCut(record, PHASE).commandsAfter.has_value());
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);

        record = recordOfCut(milliseconds{40}, milliseconds{200});
        record.rotors.back().value[1] = 1.0;
        EXPECT_FALSE(gradeCut(record, PHASE).rotorsAfter.has_value());
        EXPECT_FALSE(gradeCut(record, PHASE).isRight);
    }

    TEST(FlightGradingTest, ASampleLostIsWrong)
    {
        FlightRecord record;
        EXPECT_TRUE(areSamplesWhole(record));
        record.missingSamples = 1;
        EXPECT_FALSE(areSamplesWhole(record));
        record.missingSamples = 0;
        record.overwrittenSamples = 1;
        EXPECT_FALSE(areSamplesWhole(record));
    }

    /** @brief The rates that the sticks of a phase ask of the control, in degrees/s */
    Vector3 askedBy(const FlightPhase &phase)
    {
        const Vector3 rate =
            setpointOf(rc::scaling::sticksOf(rc::scaling::commandsOf(phase.channels))).rate;
        return {.x = rate.x / DEG, .y = rate.y / DEG, .z = rate.z / DEG};
    }

    TEST(ScriptedFlightTest, EachPhaseAsksForTheRateItExpects)
    {
        Vector3 before;
        for (const FlightPhase &phase : SCRIPTED_FLIGHT)
        {
            const Vector3 asked = askedBy(phase);
            if (phase.check == PhaseCheck::NONE)
            {
                before = asked;
                continue;
            }
            Vector3 expected;
            if (phase.turn.has_value())
            {
                expected.*(phase.turn->axis) = phase.turn->asked;
                EXPECT_NEAR(before.*(phase.turn->axis), phase.turn->before, 1.0F) << phase.name;
            }
            for (float Vector3::*const axis : {&Vector3::x, &Vector3::y, &Vector3::z})
            {
                EXPECT_NEAR(asked.*axis, expected.*axis, 1.0F) << phase.name;
            }
            before = asked;
        }
    }

    TEST(ScriptedFlightTest, EachAxisIsTurnedFromAHover)
    {
        // An axis is turned one way, then the other: only its first turn starts from a hover.
        int hovers = 0;
        for (std::size_t phase = 1; phase < SCRIPTED_FLIGHT.size(); ++phase)
        {
            const FlightPhase &played = SCRIPTED_FLIGHT.at(phase);
            const FlightPhase &before = SCRIPTED_FLIGHT.at(phase - 1);
            if (played.turn.has_value() && !before.turn.has_value())
            {
                EXPECT_EQ(before.check, PhaseCheck::HOVER) << played.name;
                ++hovers;
            }
        }
        // The roll, the pitch, the yaw and the full roll.
        EXPECT_EQ(hovers, 4);
    }

    TEST(ScriptedFlightTest, ItsScriptHoldsTheChannelsOfEachPhase)
    {
        EXPECT_TRUE(std::ranges::equal(scriptOf(SCRIPTED_FLIGHT),
                                       SCRIPTED_FLIGHT,
                                       [](const rc::RcScriptStep &step, const FlightPhase &phase) {
                                           return step.name == phase.name &&
                                                  step.length == phase.length &&
                                                  step.start == phase.channels &&
                                                  step.end == phase.channels;
                                       }));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::flight
