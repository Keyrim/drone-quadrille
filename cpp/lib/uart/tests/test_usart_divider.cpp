#include "uart/utilities/usart_divider.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace quadrille::uart
{
namespace
{
    constexpr std::uint32_t APB2_HZ = 84'000'000;

    void expectBy16(std::uint32_t baud, std::uint32_t brr)
    {
        const usart::LineRate rate = usart::lineRate(APB2_HZ, baud);
        EXPECT_FALSE(rate.oversamplesBy8) << baud;
        EXPECT_EQ(rate.brr, brr) << baud;
        EXPECT_EQ(rate.divider, brr) << baud;
    }

    void expectBy8(std::uint32_t baud, std::uint32_t divider, std::uint32_t brr)
    {
        const usart::LineRate rate = usart::lineRate(APB2_HZ, baud);
        EXPECT_TRUE(rate.oversamplesBy8) << baud;
        EXPECT_EQ(rate.divider, divider) << baud;
        EXPECT_EQ(rate.brr, brr) << baud;
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the baud rates
    // and their registers are the data of the tests

    TEST(UsartDivider, OversamplesBy16WhenTheClockAllowsIt)
    {
        expectBy16(921'600, 0x5BU); // 923077 baud
        EXPECT_EQ(usart::actualBaud(APB2_HZ, 0x5BU), 923'076U);
        expectBy16(1'000'000, 0x54U); // exact
        expectBy16(2'000'000, 0x2AU); // exact
        expectBy16(4'000'000, 0x15U); // exact
        expectBy16(5'250'000, 0x10U); // exact, the highest by 16
    }

    TEST(UsartDivider, OversamplesBy8Above)
    {
        // The fraction on 3 bits, the bit above it 0, the mantissa from bit 4.
        expectBy8(5'600'000, 15, 0x17U);
        expectBy8(8'400'000, 10, 0x12U);
        expectBy8(10'500'000, 8, 0x10U); // exact, the highest
    }

    TEST(UsartDivider, StopsAtTheHighestRate)
    {
        expectBy8(20'000'000, 8, 0x10U);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::uart
