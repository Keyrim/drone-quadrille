#include "datalink/constants/bulk_constants.hpp"
#include "datalink/utilities/udp_frame.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    using Header = std::array<std::uint8_t, udpframe::HEADER_SIZE>;

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the bytes of
    // the frames, and where they are, are the data of the tests

    constexpr udpframe::Route ROUTE{.toMac = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55},
                                    .fromMac = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE},
                                    .toIpv4 = 0xC0A8000A,   // 192.168.0.10
                                    .fromIpv4 = 0xC0A80114, // 192.168.1.20
                                    .toPort = 0x1234,
                                    .fromPort = 0xABCD};

    /** The headers of a payload to ROUTE, written over bytes that are not 0. */
    Header headerOf(std::span<const std::uint8_t> payload)
    {
        Header header{};
        header.fill(0xFF);
        udpframe::encodeHeader(ROUTE, payload, header);
        return header;
    }

    /** The checksum of UDP of a header, its last two bytes. */
    std::uint16_t udpChecksumOf(const Header &header)
    {
        return static_cast<std::uint16_t>((header.at(40) << 8U) | header.at(41));
    }

    /** What the receiver of a datagram sums, the checksum included, two bytes at a time: 0xFFFF
     *  when it is intact (RFC 768). */
    std::uint16_t sumAtTheReceiver(const Header &header, std::span<const std::uint8_t> payload)
    {
        // The addresses and the header of UDP, then the rest of the pseudo header: the protocol,
        // and the size of the datagram once more.
        const auto fromTheAddresses = std::span{header}.subspan(26);
        std::vector<std::uint8_t> covered(fromTheAddresses.begin(), fromTheAddresses.end());
        covered.insert(covered.end(), {0, 17, header.at(38), header.at(39)});
        covered.insert(covered.end(), payload.begin(), payload.end());
        if (covered.size() % 2 != 0)
        {
            covered.push_back(0);
        }
        std::uint32_t sum = 0;
        for (std::size_t i = 0; i < covered.size(); i += 2)
        {
            sum += (static_cast<std::uint32_t>(covered.at(i)) << 8U) | covered.at(i + 1);
            sum = (sum & 0xFFFFU) + (sum >> 16U);
        }
        return static_cast<std::uint16_t>(sum);
    }

    /** Bytes that differ from one to the next. */
    template <std::size_t SIZE>
    constexpr std::array<std::uint8_t, SIZE> makeBytes()
    {
        std::array<std::uint8_t, SIZE> bytes{};
        for (std::size_t i = 0; i < SIZE; ++i)
        {
            bytes.at(i) = static_cast<std::uint8_t>((i * 7) + 3);
        }
        return bytes;
    }

    TEST(UdpFrame, WritesTheHeadersOfEthernetIpv4AndUdp)
    {
        // The checksum of IPv4 by hand: 0x4500 + 0x05DC + 0x4000 + 0x4011 + 0xC0A8 + 0x0114 +
        // 0xC0A8 + 0x000A = 0x24D5B, folded 0x4D5D, whose complement is 0xB2A2. That of UDP,
        // 0xC6DD, by a program of its own.
        const Header expected{0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x02, 0xAA, 0xBB, 0xCC,
                              0xDD, 0xEE, 0x08, 0x00, //
                              0x45, 0x00, 0x05, 0xDC, 0x00, 0x00, 0x40, 0x00, 0x40, 0x11,
                              0xB2, 0xA2, 0xC0, 0xA8, 0x01, 0x14, 0xC0, 0xA8, 0x00, 0x0A, //
                              0xAB, 0xCD, 0x12, 0x34, 0x05, 0xC8, 0xC6, 0xDD};

        EXPECT_EQ(headerOf(makeBytes<BULK_BLOCK_SIZE>()), expected);
    }

    TEST(UdpFrame, ChecksAnOddPayloadAsIfA0FollowedIt)
    {
        constexpr std::array<std::uint8_t, 5> PAYLOAD{'d', 'r', 'o', 'n', 'e'};

        EXPECT_EQ(udpChecksumOf(headerOf(PAYLOAD)), 0x8682U); // by the same program
    }

    TEST(UdpFrame, IsIntactForItsReceiverWhateverTheSizeAndThePlaceOfThePayload)
    {
        alignas(std::uint32_t) constexpr auto BYTES = makeBytes<80>();

        for (std::size_t from = 0; from < sizeof(std::uint32_t); ++from)
        {
            for (std::size_t size = 1; from + size <= BYTES.size(); ++size)
            {
                const std::span<const std::uint8_t> payload = std::span{BYTES}.subspan(from, size);
                EXPECT_EQ(sumAtTheReceiver(headerOf(payload), payload), 0xFFFFU)
                    << size << " bytes from " << from;
            }
        }
    }

    TEST(UdpFrame, WritesAChecksumOf0AsAllOnes)
    {
        // The two bytes that bring the sum to 0xFFFF, whose complement is 0: "no checksum" for UDP.
        constexpr std::array<std::uint8_t, 2> PAYLOAD{0xBF, 0x69};

        EXPECT_EQ(udpChecksumOf(headerOf(PAYLOAD)), 0xFFFFU);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::datalink
