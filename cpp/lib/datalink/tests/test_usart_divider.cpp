#include "datalink/utilities/usart_divider.hpp"

#include <gtest/gtest.h>

namespace quadrille::datalink
{
namespace
{

    TEST(UsartDivider, AtTheClockOfApb2)
    {
        EXPECT_EQ(usart::divider(84'000'000, 921'600), 0x5BU); // 923077 baud
        EXPECT_EQ(usart::actualBaud(84'000'000, 0x5BU), 923'076U);
        EXPECT_EQ(usart::divider(84'000'000, 2'000'000), 0x2AU); // exact
        EXPECT_EQ(usart::divider(84'000'000, 1'000'000), 0x54U); // exact
        EXPECT_EQ(usart::divider(84'000'000, 4'000'000), 0x15U); // exact
    }

} // namespace
} // namespace quadrille::datalink
