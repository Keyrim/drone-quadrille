#include "datalink/utilities/crc16.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace quadrille::datalink
{
namespace
{

    TEST(Crc16, MatchesTheCheckValue)
    {
        const std::array<std::uint8_t, 9> text{'1', '2', '3', '4', '5', '6', '7', '8', '9'};

        EXPECT_EQ(checksum::crc16CcittFalse(text), 0x29B1);
    }

    TEST(Crc16, OfNothingIsTheInitialValue)
    {
        EXPECT_EQ(checksum::crc16CcittFalse({}), 0xFFFF);
    }

} // namespace
} // namespace quadrille::datalink
