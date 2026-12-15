#include "chip/utilities/apb_clock.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::chip
{
namespace
{

    /** @brief HCLK of the board, in Hz */
    constexpr std::uint32_t HCLK_HZ = 168'000'000U;

    TEST(ApbClock, NotDividedBelow0b100)
    {
        for (std::uint32_t ppre = 0b000U; ppre <= 0b011U; ++ppre)
        {
            EXPECT_EQ(apb::clockHz(HCLK_HZ, ppre), HCLK_HZ) << "PPRE " << ppre;
            EXPECT_EQ(apb::timerClockHz(HCLK_HZ, ppre), HCLK_HZ) << "PPRE " << ppre;
        }
    }

    TEST(ApbClock, DividedBy2To16From0b100)
    {
        EXPECT_EQ(apb::clockHz(HCLK_HZ, 0b100U), 84'000'000U);
        EXPECT_EQ(apb::clockHz(HCLK_HZ, 0b101U), 42'000'000U);
        EXPECT_EQ(apb::clockHz(HCLK_HZ, 0b110U), 21'000'000U);
        EXPECT_EQ(apb::clockHz(HCLK_HZ, 0b111U), 10'500'000U);
    }

    TEST(ApbClock, TimersAtTwiceADividedBus)
    {
        EXPECT_EQ(apb::timerClockHz(HCLK_HZ, 0b100U), 168'000'000U);
        EXPECT_EQ(apb::timerClockHz(HCLK_HZ, 0b101U), 84'000'000U);
        EXPECT_EQ(apb::timerClockHz(HCLK_HZ, 0b110U), 42'000'000U);
        EXPECT_EQ(apb::timerClockHz(HCLK_HZ, 0b111U), 21'000'000U);
    }

    TEST(ApbClock, RoundedDown)
    {
        EXPECT_EQ(apb::clockHz(15U, 0b101U), 3U);      // 15 / 4
        EXPECT_EQ(apb::timerClockHz(15U, 0b101U), 6U); // twice the bus, not 15 / 2
    }

} // namespace
} // namespace quadrille::chip
