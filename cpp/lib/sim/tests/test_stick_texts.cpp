#include "sim/types/sticks_state.hpp"
#include "window/stick_texts.hpp"

#include <gtest/gtest.h>

namespace quadrille::sim
{
namespace
{

    TEST(StickTextsTest, AStickThatComesBackGoesFromMinusFiftyToFifty)
    {
        EXPECT_EQ(centredNumberOf(-1.0F), -50);
        EXPECT_EQ(centredNumberOf(0.0F), 0);
        EXPECT_EQ(centredNumberOf(1.0F), 50);
        // To the nearest whole number.
        EXPECT_EQ(centredNumberOf(0.64F), 32);
        EXPECT_EQ(centredNumberOf(-0.251F), -13);
        EXPECT_EQ(centredNumberOf(-0.009F), 0);
        // Held within its ends.
        EXPECT_EQ(centredNumberOf(1.2F), 50);
        EXPECT_EQ(centredNumberOf(-1.2F), -50);
    }

    TEST(StickTextsTest, TheThrottleGoesFromZeroToAHundred)
    {
        EXPECT_EQ(throttleNumberOf(0.0F), 0);
        EXPECT_EQ(throttleNumberOf(1.0F), 100);
        EXPECT_EQ(throttleNumberOf(0.144F), 14);
        EXPECT_EQ(throttleNumberOf(-0.1F), 0);
        EXPECT_EQ(throttleNumberOf(1.1F), 100);
    }

    TEST(StickTextsTest, ANumberHasItsSign)
    {
        EXPECT_EQ(signedTextOf(32), "+32");
        EXPECT_EQ(signedTextOf(-12), "-12");
        EXPECT_EQ(signedTextOf(0), "0");
    }

    TEST(StickTextsTest, EachStateWithoutSticksHasItsBanner)
    {
        EXPECT_EQ(bannerOf(SticksState::LOST), "RADIO LOST");
        EXPECT_EQ(bannerOf(SticksState::NO_RADIO), "NO RADIO: MOVE A STICK");
        EXPECT_EQ(bannerOf(SticksState::NO_DRONE), "NO DRONE");
        EXPECT_EQ(bannerOf(SticksState::PAUSED), "PAUSED");
        EXPECT_EQ(bannerOf(SticksState::RECEIVING), "");
    }

} // namespace
} // namespace quadrille::sim
