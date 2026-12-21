#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/row_reorder.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the times and
    // the values of the cases are the data of the tests

    constexpr act::os::Clock::duration WINDOW{std::chrono::seconds{2}};
    constexpr std::int64_t SECOND_US = 1'000'000;

    /** @brief A row at a time, with one group and its first count */
    GroundRow rowAt(std::int64_t timeUs,
                    std::uint8_t group = 0,
                    std::int16_t count = 0,
                    std::uint32_t lost = 0,
                    std::uint32_t config = 0)
    {
        GroundRow row;
        row.timeUs = timeUs;
        row.config = config;
        row.lost = lost;
        row.samples[group].at(0) = count;
        return row;
    }

    /** @brief The times of rows */
    std::vector<std::int64_t> timesOf(const std::vector<GroundRow> &rows)
    {
        std::vector<std::int64_t> times;
        times.reserve(rows.size());
        for (const GroundRow &row : rows)
        {
            times.push_back(row.timeUs);
        }
        return times;
    }

    TEST(RowReorderTest, RowsComeOutByTime)
    {
        RowReorder reorder{WINDOW};
        reorder.add(rowAt(30));
        reorder.add(rowAt(10));
        reorder.add(rowAt(20));

        EXPECT_EQ(timesOf(reorder.takeAll()), (std::vector<std::int64_t>{10, 20, 30}));
    }

    TEST(RowReorderTest, RowsOfOneTimeMerge)
    {
        RowReorder reorder{WINDOW};
        reorder.add(rowAt(10, 0, 5, 2));
        reorder.add(rowAt(10, 3, 7, 4));

        const std::vector<GroundRow> rows = reorder.takeAll();

        ASSERT_EQ(rows.size(), 1U);
        EXPECT_EQ(rows.front().samples.size(), 2U);
        EXPECT_EQ(rows.front().samples.at(0).at(0), 5);
        EXPECT_EQ(rows.front().samples.at(3).at(0), 7);
        EXPECT_EQ(rows.front().lost, 6U);
    }

    TEST(RowReorderTest, RowsOfOneTimeUnderTwoConfigurationsStayTwo)
    {
        RowReorder reorder{WINDOW};
        reorder.add(rowAt(10, 0, 5, 2, 3));
        reorder.add(rowAt(10, 3, 7, 4, 4));

        const std::vector<GroundRow> rows = reorder.takeAll();

        ASSERT_EQ(rows.size(), 2U);
        EXPECT_EQ(rows.front().config, 3U);
        EXPECT_EQ(rows.front().samples.size(), 1U);
        EXPECT_EQ(rows.front().samples.at(0).at(0), 5);
        EXPECT_EQ(rows.front().lost, 2U);
        EXPECT_EQ(rows.back().config, 4U);
        EXPECT_EQ(rows.back().samples.size(), 1U);
        EXPECT_EQ(rows.back().samples.at(3).at(0), 7);
        EXPECT_EQ(rows.back().lost, 4U);
    }

    TEST(RowReorderTest, ARowIsHeldUntilAWindowLater)
    {
        RowReorder reorder{WINDOW};
        reorder.add(rowAt(0));
        reorder.add(rowAt(SECOND_US));
        EXPECT_TRUE(reorder.takeReady().empty());

        reorder.add(rowAt((2 * SECOND_US) - 1));
        EXPECT_TRUE(reorder.takeReady().empty());

        reorder.add(rowAt(2 * SECOND_US));
        EXPECT_EQ(timesOf(reorder.takeReady()), (std::vector<std::int64_t>{0}));
        EXPECT_TRUE(reorder.takeReady().empty());

        reorder.add(rowAt(3 * SECOND_US));
        EXPECT_EQ(timesOf(reorder.takeReady()), (std::vector<std::int64_t>{SECOND_US}));
    }

    TEST(RowReorderTest, ALateRowComesOutWhenItComes)
    {
        RowReorder reorder{WINDOW};
        reorder.add(rowAt(10 * SECOND_US));
        reorder.add(rowAt(20 * SECOND_US));
        EXPECT_EQ(timesOf(reorder.takeReady()), (std::vector<std::int64_t>{10 * SECOND_US}));

        // Older than a window before the newest: held no longer
        reorder.add(rowAt(5 * SECOND_US));

        EXPECT_EQ(timesOf(reorder.takeReady()), (std::vector<std::int64_t>{5 * SECOND_US}));
    }

    TEST(RowReorderTest, TakeAllEmptiesEverything)
    {
        RowReorder reorder{WINDOW};
        reorder.add(rowAt(1));
        reorder.add(rowAt(2));

        EXPECT_EQ(reorder.takeAll().size(), 2U);
        EXPECT_TRUE(reorder.takeAll().empty());
        EXPECT_TRUE(reorder.takeReady().empty());
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
