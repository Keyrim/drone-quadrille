#include "check_groups.hpp"

#include "telemetry/models/channel_spec.hpp"
#include "telemetry/utilities/counts.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{
namespace
{

    /** @brief A group of the check: its path and its channels */
    struct CheckGroup
    {
        std::string_view path;
        std::span<const ChannelSpec> channels;
    };

    /** @brief The groups the checks publish */
    constexpr std::array<CheckGroup, 3> GROUPS{{
        {.path = CheckGroups::FAST_PATH, .channels = CheckGroups::FAST_CHANNELS},
        {.path = CheckGroups::WIDE_PATH, .channels = CheckGroups::WIDE_CHANNELS},
        {.path = CheckGroups::SLOW_PATH, .channels = CheckGroups::SLOW_CHANNELS},
    }};

    /** @brief The times each channel is computed at */
    constexpr std::int64_t TIMES = 10'000;
    /** @brief The first of them: negative, so that the times cross zero */
    constexpr std::int64_t FIRST_US = -5'000'000;
    /** @brief The time between two of them: a cycle of the check */
    constexpr std::int64_t STEP_US = 1'000;

    /** @brief The time of the i-th time of the tests */
    std::int64_t timeOf(std::int64_t i)
    {
        return FIRST_US + (i * STEP_US);
    }

    TEST(CheckGroupsTest, CheckValuesSurviveTheCounts)
    {
        for (const CheckGroup &group : GROUPS)
        {
            for (std::size_t channel = 0; channel < group.channels.size(); ++channel)
            {
                const float scale = group.channels[channel].scale;
                for (std::int64_t i = 0; i < TIMES; ++i)
                {
                    const std::int16_t expected = expectedCount(group.path, channel, timeOf(i));
                    ASSERT_EQ(toCount(static_cast<float>(expected) * scale, scale, 0.0F), expected)
                        << group.path << " channel " << channel << " at " << timeOf(i) << " us";
                }
            }
        }
    }

    TEST(CheckGroupsTest, TheSawtoothCoversTheRange)
    {
        for (const CheckGroup &group : GROUPS)
        {
            for (std::size_t channel = 0; channel < group.channels.size(); ++channel)
            {
                std::int16_t lowest = std::numeric_limits<std::int16_t>::max();
                std::int16_t highest = std::numeric_limits<std::int16_t>::min();
                for (std::int64_t i = 0; i < TIMES; ++i)
                {
                    const std::int16_t count = expectedCount(group.path, channel, timeOf(i));
                    lowest = std::min(lowest, count);
                    highest = std::max(highest, count);
                }
                EXPECT_EQ(lowest, std::numeric_limits<std::int16_t>::min())
                    << group.path << " channel " << channel;
                EXPECT_EQ(highest, std::numeric_limits<std::int16_t>::max())
                    << group.path << " channel " << channel;
            }
        }
    }

} // namespace
} // namespace quadrille::telemetry
