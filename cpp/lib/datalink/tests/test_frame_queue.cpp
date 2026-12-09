#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/frame.hpp"
#include "datalink/services/frame_queue.hpp"
#include "datalink/types/neighbour.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    constexpr Neighbour FROM = 3;
    constexpr std::uint8_t ROUNDS = 5;

    TEST(FrameQueue, GivesTheFramesBackInOrder)
    {
        std::array<Frame, 2> frames{};
        FrameQueue queue{frames};
        const std::array<std::uint8_t, 2> first{1, 2};
        const std::array<std::uint8_t, 1> second{3};

        ASSERT_EQ(queue.push(FROM, first, 1), FrameQueue::PushResult::OK);
        ASSERT_EQ(queue.push(FROM + 1, second), FrameQueue::PushResult::OK);

        const std::optional<Frame> out = queue.pop();
        ASSERT_TRUE(out.has_value());
        const Frame firstOut = out.value_or(Frame{});
        EXPECT_EQ(firstOut.from, FROM);
        EXPECT_EQ(firstOut.link, 1);
        EXPECT_TRUE(std::ranges::equal(std::span(firstOut.bytes).first(firstOut.size), first));
        const std::optional<Frame> next = queue.pop();
        ASSERT_TRUE(next.has_value());
        const Frame secondOut = next.value_or(Frame{});
        EXPECT_EQ(secondOut.from, FROM + 1);
        EXPECT_TRUE(std::ranges::equal(std::span(secondOut.bytes).first(secondOut.size), second));
        EXPECT_FALSE(queue.pop().has_value());
    }

    TEST(FrameQueue, RefusesAFrameWhenFull)
    {
        std::array<Frame, 1> frames{};
        FrameQueue queue{frames};
        const std::array<std::uint8_t, 1> bytes{1};

        EXPECT_EQ(queue.push(FROM, bytes), FrameQueue::PushResult::OK);
        EXPECT_EQ(queue.push(FROM, bytes), FrameQueue::PushResult::FULL);
        ASSERT_TRUE(queue.pop().has_value());
        EXPECT_EQ(queue.push(FROM, bytes), FrameQueue::PushResult::OK);
    }

    TEST(FrameQueue, RefusesAFrameLongerThanABlock)
    {
        std::array<Frame, 1> frames{};
        FrameQueue queue{frames};
        const std::vector<std::uint8_t> tooLong(BLOCK_SIZE + 1, 0);

        EXPECT_EQ(queue.push(FROM, tooLong), FrameQueue::PushResult::TOO_LARGE);
        EXPECT_FALSE(queue.pop().has_value());
    }

    TEST(FrameQueue, WrapsAroundItsPlaces)
    {
        std::array<Frame, 2> frames{};
        FrameQueue queue{frames};
        std::vector<std::uint8_t> popped;

        for (std::uint8_t value = 0; value < ROUNDS; ++value)
        {
            const std::array<std::uint8_t, 1> bytes{value};
            ASSERT_EQ(queue.push(FROM, bytes), FrameQueue::PushResult::OK);
            const std::optional<Frame> out = queue.pop();
            ASSERT_TRUE(out.has_value());
            popped.push_back(out.value_or(Frame{}).bytes[0]);
        }

        EXPECT_EQ(popped, (std::vector<std::uint8_t>{0, 1, 2, 3, 4}));
    }

} // namespace
} // namespace quadrille::datalink
