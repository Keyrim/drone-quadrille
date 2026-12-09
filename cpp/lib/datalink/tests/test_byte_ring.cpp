#include "datalink/services/byte_ring.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::datalink
{
namespace
{
    constexpr std::size_t CAPACITY = 8;
    constexpr std::size_t SIX = 6;

    std::vector<std::uint8_t> sequence(std::uint8_t first, std::size_t count)
    {
        std::vector<std::uint8_t> bytes(count);
        for (std::size_t i = 0; i < count; ++i)
        {
            bytes.at(i) = static_cast<std::uint8_t>(first + i);
        }
        return bytes;
    }

    TEST(ByteRing, PushesAndConsumesInOrder)
    {
        std::array<std::uint8_t, CAPACITY> storage{};
        ByteRing ring{storage};
        EXPECT_EQ(ring.size(), 0U);
        EXPECT_EQ(ring.room(), CAPACITY);
        EXPECT_TRUE(ring.oldest().empty());

        const auto first = sequence(10, 3);
        const auto second = sequence(20, 2);
        ASSERT_TRUE(ring.push(first));
        ASSERT_TRUE(ring.push(second));
        EXPECT_EQ(ring.size(), 5U);
        EXPECT_EQ(ring.room(), 3U);

        auto held = ring.oldest();
        ASSERT_EQ(held.size(), 5U);
        EXPECT_EQ(held[0], 10U);
        EXPECT_EQ(held[2], 12U);
        EXPECT_EQ(held[3], 20U);
        EXPECT_EQ(held[4], 21U);

        ring.consume(3);
        EXPECT_EQ(ring.size(), 2U);
        EXPECT_EQ(ring.room(), 6U);
        held = ring.oldest();
        ASSERT_EQ(held.size(), 2U);
        EXPECT_EQ(held[0], 20U);
        EXPECT_EQ(held[1], 21U);

        ring.consume(2);
        EXPECT_EQ(ring.size(), 0U);
        EXPECT_TRUE(ring.oldest().empty());
    }

    TEST(ByteRing, WrapsInTwoRuns)
    {
        std::array<std::uint8_t, CAPACITY> storage{};
        ByteRing ring{storage};
        ASSERT_TRUE(ring.push(sequence(0, SIX)));
        ring.consume(SIX);

        const auto pushed = sequence(100, 5);
        ASSERT_TRUE(ring.push(pushed));
        EXPECT_EQ(ring.size(), 5U);

        auto held = ring.oldest();
        ASSERT_EQ(held.size(), 2U);
        EXPECT_TRUE(std::equal(held.begin(), held.end(), pushed.begin()));

        ring.consume(2);
        held = ring.oldest();
        ASSERT_EQ(held.size(), 3U);
        EXPECT_TRUE(std::equal(held.begin(), held.end(), pushed.begin() + 2));

        ring.consume(3);
        EXPECT_EQ(ring.size(), 0U);
        EXPECT_EQ(ring.room(), CAPACITY);
    }

    TEST(ByteRing, RefusesWholeWhenNoRoom)
    {
        std::array<std::uint8_t, CAPACITY> storage{};
        ByteRing ring{storage};
        ASSERT_TRUE(ring.push(sequence(0, SIX)));

        EXPECT_FALSE(ring.push(sequence(50, 3)));
        EXPECT_EQ(ring.size(), 6U);
        EXPECT_EQ(ring.room(), 2U);
        EXPECT_EQ(ring.oldest().size(), 6U);
    }

} // namespace
} // namespace quadrille::datalink
