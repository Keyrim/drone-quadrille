#include "i2c/models/fast_mode_timing.hpp"
#include "i2c/utilities/fast_mode.hpp"

#include <gtest/gtest.h>

namespace quadrille::i2c
{
namespace
{

    TEST(FastMode, AtTheClockOfApb1) // 42 MHz, the board
    {
        const FastModeTiming t = timing::fastMode(42'000'000);
        EXPECT_EQ(t.result, FastModeTiming::Result::OK);
        EXPECT_EQ(t.freq, 42U);  // CR2.FREQ, in MHz
        EXPECT_EQ(t.ccr, 35U);   // 42 MHz / (3 x 400 kHz), DUTY 0: exactly 400 kHz
        EXPECT_EQ(t.trise, 13U); // floor(300 ns x 42 MHz) + 1
    }

    TEST(FastMode, NeverFasterThan400kHz) // CCR rounded up
    {
        EXPECT_EQ(timing::fastMode(10'000'000).ccr, 9U); // 370 kHz, not 8 (417 kHz)
        EXPECT_EQ(timing::fastMode(10'000'000).trise, 4U);
    }

    TEST(FastMode, TheRangeOfTheClock) // fast mode needs 4 MHz; FREQ takes 42 MHz at most
    {
        EXPECT_EQ(timing::fastMode(4'000'000).result, FastModeTiming::Result::OK);
        EXPECT_EQ(timing::fastMode(3'999'999).result, FastModeTiming::Result::CLOCK_TOO_SLOW);
        EXPECT_EQ(timing::fastMode(42'000'001).result, FastModeTiming::Result::CLOCK_TOO_FAST);
    }

} // namespace
} // namespace quadrille::i2c
