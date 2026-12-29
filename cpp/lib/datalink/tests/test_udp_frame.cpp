#include "datalink/utilities/udp_frame.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{
namespace
{

    TEST(UdpFrame, WritesTheHeadersOfEthernetIpv4AndUdp)
    {
        const udpframe::Route route{.toMac = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55},
                                    .fromMac = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE},
                                    .toIpv4 = 0xC0A8000A,   // 192.168.0.10
                                    .fromIpv4 = 0xC0A80114, // 192.168.1.20
                                    .toPort = 0x1234,
                                    .fromPort = 0xABCD};
        constexpr std::size_t PAYLOAD = 1472;
        constexpr std::uint8_t DIRTY = 0xFF;
        std::array<std::uint8_t, udpframe::HEADER_SIZE> header{};
        header.fill(DIRTY);

        udpframe::encodeHeader(route, PAYLOAD, header);

        // The checksum by hand: 0x4500 + 0x05DC + 0x4000 + 0x4011 + 0xC0A8 + 0x0114 + 0xC0A8 +
        // 0x000A = 0x24D5B, folded 0x4D5D, whose complement is 0xB2A2.
        const std::array<std::uint8_t, udpframe::HEADER_SIZE> expected{
            0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x08, 0x00, //
            0x45, 0x00, 0x05, 0xDC, 0x00, 0x00, 0x40, 0x00, 0x40, 0x11, 0xB2, 0xA2, 0xC0, 0xA8,
            0x01, 0x14, 0xC0, 0xA8, 0x00, 0x0A, //
            0xAB, 0xCD, 0x12, 0x34, 0x05, 0xC8, 0x00, 0x00};
        EXPECT_EQ(header, expected);
    }

} // namespace
} // namespace quadrille::datalink
