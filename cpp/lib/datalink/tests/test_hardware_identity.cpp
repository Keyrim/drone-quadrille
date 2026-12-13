#include "datalink/utilities/hardware_identity.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace quadrille::datalink
{
namespace
{

    TEST(HardwareIdentity, UniqueIdIsTheFnv1aOfItsTwelveBytes)
    {
        const std::array<std::uint32_t, 3> zero{0, 0, 0};
        EXPECT_EQ(identityFromUniqueId(zero), 0x5467b0da1d106495ULL);
        const std::array<std::uint32_t, 3> words{0x12345678, 0x9ABCDEF0, 0x0F1E2D3C};
        EXPECT_EQ(identityFromUniqueId(words), 0xae11aae9b6bcd9f1ULL);
    }

    TEST(HardwareIdentity, UniqueIdsThatDifferByOneBitDiffer)
    {
        const std::array<std::uint32_t, 3> a{0x12345678, 0x9ABCDEF0, 0x0F1E2D3C};
        const std::array<std::uint32_t, 3> b{0x12345679, 0x9ABCDEF0, 0x0F1E2D3C};
        EXPECT_NE(identityFromUniqueId(a), identityFromUniqueId(b));
    }

    TEST(HardwareIdentity, MacFillsTheLow48BitsFirstByteHighest)
    {
        const std::array<std::uint8_t, MAC_BYTES> mac{0x34, 0x85, 0x18, 0x01, 0x02, 0xFF};
        EXPECT_EQ(identityFromMac(mac), 0x0000'3485'1801'02FFULL);
    }

    TEST(HardwareIdentity, MacOfSixFfBytesKeepsTheHigh16BitsZero)
    {
        const std::array<std::uint8_t, MAC_BYTES> mac{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        EXPECT_EQ(identityFromMac(mac), 0x0000'FFFF'FFFF'FFFFULL);
    }

} // namespace
} // namespace quadrille::datalink
