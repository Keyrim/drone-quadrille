#include "uart/utilities/ring_read.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::uart
{
namespace
{
    constexpr std::size_t RING_SIZE = 16;

    std::array<std::uint8_t, RING_SIZE> numbered()
    {
        std::array<std::uint8_t, RING_SIZE> bytes{};
        for (std::size_t i = 0; i < bytes.size(); ++i)
        {
            bytes.at(i) = static_cast<std::uint8_t>(i);
        }
        return bytes;
    }

    TEST(RingRead, InOrderWithoutWrap)
    {
        const auto bytes = numbered();

        const auto pieces = ring::received(bytes, 2, 7);

        ASSERT_EQ(pieces.first.size(), 5U);
        EXPECT_EQ(&pieces.first.front(), &bytes.at(2));
        EXPECT_EQ(pieces.first.front(), 2U);
        EXPECT_EQ(pieces.first.back(), 6U);
        EXPECT_TRUE(pieces.second.empty());
    }

    TEST(RingRead, WrapsTheEndOfTheRing)
    {
        const auto bytes = numbered();

        const auto pieces = ring::received(bytes, 12, 3);

        ASSERT_EQ(pieces.first.size(), 4U);
        EXPECT_EQ(&pieces.first.front(), &bytes.at(12));
        EXPECT_EQ(pieces.first.back(), 15U);
        ASSERT_EQ(pieces.second.size(), 3U);
        EXPECT_EQ(pieces.second.data(), bytes.data());
        EXPECT_EQ(pieces.second.back(), 2U);
    }

    TEST(RingRead, NothingWhenFromEqualsTo)
    {
        const auto bytes = numbered();

        const auto pieces = ring::received(bytes, 9, 9);

        EXPECT_TRUE(pieces.first.empty());
        EXPECT_TRUE(pieces.second.empty());
    }

    TEST(LapWatch, NoMarkIsNoLap)
    {
        ring::LapWatch watch;

        EXPECT_FALSE(watch.takeLapped());
    }

    TEST(LapWatch, TwoMarksBetweenTwoReadsAreNoLap)
    {
        // The DMA wrote less than the whole ring: it passed its half and its end at most.
        ring::LapWatch watch;
        watch.onMark();
        watch.onMark();

        EXPECT_FALSE(watch.takeLapped());
    }

    TEST(LapWatch, AThirdMarkBetweenTwoReadsIsALap)
    {
        ring::LapWatch watch;
        watch.onMark();
        watch.onMark();
        watch.onMark();

        EXPECT_TRUE(watch.takeLapped());
    }

    TEST(LapWatch, EachReadCountsFromZero)
    {
        // Three marks over two reads: each read saw two at most.
        ring::LapWatch watch;
        watch.onMark();
        watch.onMark();
        EXPECT_FALSE(watch.takeLapped());
        watch.onMark();
        EXPECT_FALSE(watch.takeLapped());

        // A lap is told once, at the read that finds it.
        for (std::uint32_t i = 0; i <= ring::LapWatch::MARKS_WITHOUT_LAP; ++i)
        {
            watch.onMark();
        }
        EXPECT_TRUE(watch.takeLapped());
        EXPECT_FALSE(watch.takeLapped());
    }

} // namespace
} // namespace quadrille::uart
