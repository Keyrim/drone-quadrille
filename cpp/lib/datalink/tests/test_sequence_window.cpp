#include "datalink/services/sequence_window.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::datalink
{
namespace
{

    using Place = SequenceWindow::Place;

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

    constexpr std::int64_t LAST_FOLLOWED = SequenceWindow::SIZE - 1;

    TEST(SequenceWindow, MovesOnWithTheNumbersThatComeInOrder)
    {
        SequenceWindow window;

        EXPECT_EQ(window.placeOf(0), Place::NEW);
        EXPECT_EQ(window.take(0), 1U);
        EXPECT_EQ(window.take(0), 1U);

        EXPECT_EQ(window.above(), 0U);
        EXPECT_EQ(window.placeOf(-1), Place::DUPLICATE);
    }

    TEST(SequenceWindow, MovesOverWhatCameOnceTheHoleBeforeItDoes)
    {
        SequenceWindow window;

        EXPECT_EQ(window.take(1), 0U);
        EXPECT_EQ(window.take(3), 0U);
        EXPECT_EQ(window.above(), 0b101U);

        EXPECT_EQ(window.take(0), 2U);

        EXPECT_EQ(window.above(), 0b1U);
    }

    TEST(SequenceWindow, FollowsSizeNumbersTheFirstMissingOneIncluded)
    {
        SequenceWindow window;

        EXPECT_EQ(window.placeOf(LAST_FOLLOWED), Place::NEW);
        EXPECT_EQ(window.placeOf(LAST_FOLLOWED + 1), Place::TOO_FAR);
        EXPECT_EQ(window.take(LAST_FOLLOWED + 1), 0U);
        EXPECT_EQ(window.above(), 0U);

        EXPECT_EQ(window.take(LAST_FOLLOWED), 0U);

        EXPECT_EQ(window.above(), std::uint64_t{1} << (LAST_FOLLOWED - 1));
    }

    TEST(SequenceWindow, MovesOverAWindowWholeButItsFirstNumber)
    {
        SequenceWindow window;
        for (std::int64_t ahead = 1; ahead <= LAST_FOLLOWED; ++ahead)
        {
            EXPECT_EQ(window.take(ahead), 0U);
        }

        EXPECT_EQ(window.take(0), SequenceWindow::SIZE);

        EXPECT_EQ(window.above(), 0U);
    }

    TEST(SequenceWindow, KnowsANumberThatCameAlready)
    {
        SequenceWindow window;
        (void)window.take(2);

        EXPECT_EQ(window.placeOf(2), Place::DUPLICATE);
        EXPECT_EQ(window.take(2), 0U);
        EXPECT_EQ(window.take(-1), 0U);
        EXPECT_EQ(window.above(), 0b10U);
    }

    TEST(SequenceWindow, GivesUpNothingWhenItSkipsNoNumber)
    {
        SequenceWindow window;
        (void)window.take(1);

        const SequenceWindow::Skip skip = window.skip(0);

        EXPECT_EQ(skip.moved, 0U);
        EXPECT_EQ(skip.missing, 0U);
        EXPECT_EQ(window.above(), 0b1U);
    }

    TEST(SequenceWindow, KeepsWhatCameAfterTheNumbersItSkips)
    {
        SequenceWindow window;
        (void)window.take(5);

        const SequenceWindow::Skip skip = window.skip(3);

        EXPECT_EQ(skip.moved, 3U);
        EXPECT_EQ(skip.missing, 3U);
        EXPECT_EQ(window.placeOf(2), Place::DUPLICATE);
        EXPECT_EQ(window.above(), 0b10U);
    }

    TEST(SequenceWindow, CountsAsMissingOnlyThoseSkippedThatNeverCame)
    {
        SequenceWindow window;
        (void)window.take(1);
        (void)window.take(3);

        const SequenceWindow::Skip skip = window.skip(5);

        EXPECT_EQ(skip.moved, 5U);
        EXPECT_EQ(skip.missing, 3U);
        EXPECT_EQ(window.above(), 0U);
    }

    TEST(SequenceWindow, MovesOverTheNumbersThatCameRightAfterThoseItSkips)
    {
        SequenceWindow window;
        (void)window.take(3);
        (void)window.take(4);
        (void)window.take(6);

        const SequenceWindow::Skip skip = window.skip(3);

        EXPECT_EQ(skip.moved, 5U);
        EXPECT_EQ(skip.missing, 3U);
        EXPECT_EQ(window.above(), 0b1U);
    }

    TEST(SequenceWindow, SkipsItsWholeSize)
    {
        SequenceWindow window;
        (void)window.take(LAST_FOLLOWED);

        const SequenceWindow::Skip skip = window.skip(SequenceWindow::SIZE);

        EXPECT_EQ(skip.moved, SequenceWindow::SIZE);
        EXPECT_EQ(skip.missing, SequenceWindow::SIZE - 1);
        EXPECT_EQ(window.above(), 0U);
    }

    TEST(SequenceWindow, SkipsMoreThanItFollows)
    {
        SequenceWindow window;
        (void)window.take(1);
        (void)window.take(2);

        const SequenceWindow::Skip skip = window.skip(1000);

        EXPECT_EQ(skip.moved, 1000U);
        EXPECT_EQ(skip.missing, 998U);
        EXPECT_EQ(window.above(), 0U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::datalink
