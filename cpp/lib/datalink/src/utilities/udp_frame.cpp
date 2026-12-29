#include "datalink/utilities/udp_frame.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::udpframe
{
namespace
{
    constexpr std::size_t IPV4_AT = 14;
    constexpr std::size_t IPV4_SIZE = 20;
    constexpr std::size_t IPV4_CHECKSUM_AT = IPV4_AT + 10;
    constexpr std::size_t UDP_SIZE = 8;
    static_assert(IPV4_AT + IPV4_SIZE + UDP_SIZE == HEADER_SIZE);

    constexpr std::uint16_t ETHERTYPE_IPV4 = 0x0800;
    /** @brief Version 4, a header of 5 words, then the default class of service */
    constexpr std::uint16_t VERSION_AND_SERVICE = 0x4500;
    /** @brief The datagram is never cut, so its identification is not used (RFC 6864) */
    constexpr std::uint16_t DO_NOT_FRAGMENT = 0x4000;
    /** @brief 64 hops, then the number of UDP */
    constexpr std::uint16_t TTL_AND_PROTOCOL = 0x4011;

    constexpr unsigned BYTE_BITS = 8;
    constexpr unsigned HALF_BITS = 16;
    constexpr std::uint32_t HALF_MASK = 0xFFFF;

    /** @brief Writes values one behind the other, in the order of the network */
    class Writer
    {
      public:
        explicit Writer(std::span<std::uint8_t> out)
            : m_left(out)
        {
        }

        void put(std::span<const std::uint8_t> bytes)
        {
            std::ranges::copy(bytes, m_left.begin());
            m_left = m_left.subspan(bytes.size());
        }

        void put16(std::uint16_t value)
        {
            m_left[0] = static_cast<std::uint8_t>(value >> BYTE_BITS);
            m_left[1] = static_cast<std::uint8_t>(value);
            m_left = m_left.subspan(2);
        }

        void put32(std::uint32_t value)
        {
            put16(static_cast<std::uint16_t>(value >> HALF_BITS));
            put16(static_cast<std::uint16_t>(value));
        }

      private:
        std::span<std::uint8_t> m_left;
    };

    /** @brief The checksum of a header whose checksum reads 0 (RFC 1071) */
    std::uint16_t checksumOf(std::span<const std::uint8_t> header)
    {
        std::uint32_t sum = 0;
        for (std::size_t i = 0; i + 1 < header.size(); i += 2)
        {
            sum += (static_cast<std::uint32_t>(header[i]) << BYTE_BITS) | header[i + 1];
        }
        while (sum > HALF_MASK)
        {
            sum = (sum & HALF_MASK) + (sum >> HALF_BITS);
        }
        return static_cast<std::uint16_t>(~sum);
    }
} // namespace

void encodeHeader(const Route &route,
                  std::size_t payloadSize,
                  std::span<std::uint8_t, HEADER_SIZE> out)
{
    Writer writer{out};
    writer.put(route.toMac);
    writer.put(route.fromMac);
    writer.put16(ETHERTYPE_IPV4);

    writer.put16(VERSION_AND_SERVICE);
    writer.put16(static_cast<std::uint16_t>(IPV4_SIZE + UDP_SIZE + payloadSize));
    writer.put16(0);
    writer.put16(DO_NOT_FRAGMENT);
    writer.put16(TTL_AND_PROTOCOL);
    writer.put16(0); // the checksum, below
    writer.put32(route.fromIpv4);
    writer.put32(route.toIpv4);

    writer.put16(route.fromPort);
    writer.put16(route.toPort);
    writer.put16(static_cast<std::uint16_t>(UDP_SIZE + payloadSize));
    writer.put16(0); // no checksum

    Writer{out.subspan(IPV4_CHECKSUM_AT)}.put16(checksumOf(out.subspan(IPV4_AT, IPV4_SIZE)));
}

} // namespace quadrille::datalink::udpframe
