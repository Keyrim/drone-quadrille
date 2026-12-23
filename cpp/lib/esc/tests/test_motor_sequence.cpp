#include "motor_sequence.hpp"

#include "esc/models/esc_commands.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <string_view>

namespace quadrille::esc
{
namespace
{

    using std::chrono::milliseconds;
    using Levels = std::array<float, ESC_OUTPUTS>;

    constexpr std::array<std::string_view, ESC_OUTPUTS> NAMES{"one", "two", "three", "four"};
    constexpr float LEVEL{0.08F};
    constexpr float CLIMB_LEVEL{0.866F};
    constexpr float NO_CLIMB{0.0F};

    constexpr Levels STOPPED{0.0F, 0.0F, 0.0F, 0.0F};
    constexpr Levels ALL{LEVEL, LEVEL, LEVEL, LEVEL};
    constexpr Levels CLIMB{CLIMB_LEVEL, CLIMB_LEVEL, CLIMB_LEVEL, CLIMB_LEVEL};

    /** When the phases of the four start and end, from the start of the sequence */
    constexpr milliseconds ALL_START{15'000};
    constexpr milliseconds ALL_END{17'000};
    constexpr milliseconds CLIMB_END{18'000};

    /** The time watched, past the end of the sequence */
    constexpr milliseconds WATCHED{20'000};

    /** The levels of a sequence at a time */
    Levels levelsAt(const MotorSequence &sequence, milliseconds elapsed)
    {
        return sequence.at(phaseAt(sequence, elapsed)).levels;
    }

    /** The name of the phase of a sequence at a time */
    std::string_view nameAt(const MotorSequence &sequence, milliseconds elapsed)
    {
        return sequence.at(phaseAt(sequence, elapsed)).name;
    }

    /** How many motors a sequence turns at a time */
    std::ptrdiff_t turningAt(const MotorSequence &sequence, milliseconds elapsed)
    {
        return std::ranges::count_if(levelsAt(sequence, elapsed),
                                     [](float level) { return level > 0.0F; });
    }

    // NOLINTBEGIN(*-magic-numbers): the times of the sequence, in milliseconds

    TEST(MotorSequenceTest, StopsThenEachAloneThenTheFour)
    {
        const MotorSequence sequence = sequenceOf(NAMES, LEVEL, NO_CLIMB);

        EXPECT_EQ(levelsAt(sequence, milliseconds{0}), STOPPED);
        EXPECT_EQ(levelsAt(sequence, milliseconds{2999}), STOPPED);
        EXPECT_EQ(levelsAt(sequence, milliseconds{3000}), (Levels{LEVEL, 0.0F, 0.0F, 0.0F}));
        EXPECT_EQ(levelsAt(sequence, milliseconds{4999}), (Levels{LEVEL, 0.0F, 0.0F, 0.0F}));
        EXPECT_EQ(levelsAt(sequence, milliseconds{5000}), STOPPED);
        EXPECT_EQ(levelsAt(sequence, milliseconds{6000}), (Levels{0.0F, LEVEL, 0.0F, 0.0F}));
        EXPECT_EQ(levelsAt(sequence, milliseconds{9000}), (Levels{0.0F, 0.0F, LEVEL, 0.0F}));
        EXPECT_EQ(levelsAt(sequence, milliseconds{12'000}), (Levels{0.0F, 0.0F, 0.0F, LEVEL}));
        EXPECT_EQ(levelsAt(sequence, milliseconds{14'999}), STOPPED);
        EXPECT_EQ(levelsAt(sequence, milliseconds{15'000}), ALL);
        EXPECT_EQ(levelsAt(sequence, milliseconds{16'999}), ALL);
    }

    TEST(MotorSequenceTest, EndsStoppedForGood)
    {
        const MotorSequence sequence = sequenceOf(NAMES, LEVEL, NO_CLIMB);

        for (const milliseconds elapsed : {milliseconds{17'000}, milliseconds{3'600'000}})
        {
            EXPECT_EQ(phaseAt(sequence, elapsed), sequence.size() - 1) << elapsed.count() << " ms";
            EXPECT_EQ(levelsAt(sequence, elapsed), STOPPED) << elapsed.count() << " ms";
        }
    }

    TEST(MotorSequenceTest, ClimbsAfterTheFour)
    {
        const MotorSequence sequence = sequenceOf(NAMES, LEVEL, CLIMB_LEVEL);

        EXPECT_EQ(levelsAt(sequence, milliseconds{16'999}), ALL);
        EXPECT_EQ(levelsAt(sequence, milliseconds{17'000}), CLIMB);
        EXPECT_EQ(levelsAt(sequence, milliseconds{17'999}), CLIMB);
        EXPECT_EQ(levelsAt(sequence, milliseconds{18'000}), STOPPED);
        EXPECT_EQ(phaseAt(sequence, milliseconds{18'000}), sequence.size() - 1);
    }

    TEST(MotorSequenceTest, NamesTheMotorThatTurns)
    {
        const MotorSequence sequence = sequenceOf(NAMES, LEVEL, NO_CLIMB);

        EXPECT_EQ(nameAt(sequence, milliseconds{3000}), "one");
        EXPECT_EQ(nameAt(sequence, milliseconds{6000}), "two");
        EXPECT_EQ(nameAt(sequence, milliseconds{9000}), "three");
        EXPECT_EQ(nameAt(sequence, milliseconds{12'000}), "four");
    }

    // NOLINTEND(*-magic-numbers)

    TEST(MotorSequenceTest, OneMotorAtMostButInThePhasesOfTheFour)
    {
        const MotorSequence sequence = sequenceOf(NAMES, LEVEL, NO_CLIMB);
        for (milliseconds elapsed{0}; elapsed < WATCHED; ++elapsed)
        {
            const bool isAll = elapsed >= ALL_START && elapsed < ALL_END;
            ASSERT_LE(turningAt(sequence, elapsed), isAll ? 4 : 1) << elapsed.count() << " ms";
        }
    }

    TEST(MotorSequenceTest, OneMotorAtMostWithTheClimbToo)
    {
        const MotorSequence sequence = sequenceOf(NAMES, LEVEL, CLIMB_LEVEL);
        for (milliseconds elapsed{0}; elapsed < WATCHED; ++elapsed)
        {
            const bool isAll = elapsed >= ALL_START && elapsed < CLIMB_END;
            ASSERT_LE(turningAt(sequence, elapsed), isAll ? 4 : 1) << elapsed.count() << " ms";
        }
    }

} // namespace
} // namespace quadrille::esc
