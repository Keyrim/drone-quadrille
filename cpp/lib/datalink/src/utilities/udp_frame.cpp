#include "datalink/utilities/udp_frame.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>

namespace quadrille::datalink::udpframe
{
namespace
{
    constexpr std::size_t IPV4_AT = 14;
    constexpr std::size_t IPV4_SIZE = 20;
    constexpr std::size_t IPV4_CHECKSUM_AT = IPV4_AT + 10;
    /** @brief The two addresses, the last of the header of IPv4: that of UDP follows them */
    constexpr std::size_t IPV4_ADDRESSES_AT = IPV4_AT + 12;
    constexpr std::size_t UDP_AT = IPV4_AT + IPV4_SIZE;
    constexpr std::size_t UDP_SIZE = 8;
    constexpr std::size_t UDP_CHECKSUM_AT = UDP_AT + 6;
    static_assert(UDP_AT + UDP_SIZE == HEADER_SIZE);

    constexpr std::uint16_t ETHERTYPE_IPV4 = 0x0800;
    /** @brief Version 4, a header of 5 words, then the default class of service */
    constexpr std::uint16_t VERSION_AND_SERVICE = 0x4500;
    /** @brief The datagram is never cut, so its identification is not used (RFC 6864) */
    constexpr std::uint16_t DO_NOT_FRAGMENT = 0x4000;
    /** @brief The number of UDP */
    constexpr std::uint16_t UDP_PROTOCOL = 0x11;
    /** @brief 64 hops, then the protocol */
    constexpr std::uint16_t TTL_AND_PROTOCOL = 0x4000 | UDP_PROTOCOL;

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

    /** @brief The two bytes of a checksum, in the order of the network */
    using Checksum = std::array<std::uint8_t, sizeof(std::uint16_t)>;

    /**
     * @brief Sums bytes two at a time, an odd last one as if a 0 followed it (RFC 1071)
     * @note The pairs are read in the order of the memory: the checksum comes out in that order,
     *       whatever the order of the processor.
     * @return The sum, for checksumOf(), which may be added to others
     */
    std::uint64_t sumOf(std::span<const std::uint8_t> bytes)
    {
        std::uint64_t sum = 0;
        // Two pairs at once, the carries kept above them. The compiler is told of the alignment: it
        // would load a word byte by byte on a processor that has no other way.
        constexpr std::size_t WORD_SIZE = sizeof(std::uint32_t);
        if (std::bit_cast<std::uintptr_t>(bytes.data()) % alignof(std::uint32_t) == 0)
        {
            while (bytes.size() >= WORD_SIZE)
            {
                std::uint32_t word = 0;
                std::memcpy(&word,
                            std::assume_aligned<alignof(std::uint32_t)>(bytes.data()),
                            WORD_SIZE);
                sum += word;
                bytes = bytes.subspan(WORD_SIZE);
            }
        }
        while (bytes.size() >= sizeof(std::uint16_t))
        {
            std::uint16_t pair = 0;
            std::memcpy(&pair, bytes.data(), sizeof pair);
            sum += pair;
            bytes = bytes.subspan(sizeof pair);
        }
        if (!bytes.empty())
        {
            sum += std::bit_cast<std::uint16_t>(std::array<std::uint8_t, 2>{bytes.front(), 0});
        }
        return sum;
    }

    /** @brief The checksum of what sumOf() summed */
    Checksum checksumOf(std::uint64_t sum)
    {
        while (sum > HALF_MASK)
        {
            sum = (sum & HALF_MASK) + (sum >> HALF_BITS);
        }
        return std::bit_cast<Checksum>(static_cast<std::uint16_t>(~sum));
    }

    /** @brief The checksum of a UDP datagram, whose headers are written but for it (RFC 768) */
    Checksum udpChecksumOf(std::span<const std::uint8_t, HEADER_SIZE> headers,
                           std::span<const std::uint8_t> payload)
    {
        // The pseudo header: the two addresses, the protocol, and the size of the datagram.
        std::array<std::uint8_t, 2 * sizeof(std::uint16_t)> protocolAndSize{};
        Writer writer{protocolAndSize};
        writer.put16(UDP_PROTOCOL);
        writer.put16(static_cast<std::uint16_t>(UDP_SIZE + payload.size()));
        const Checksum checksum = checksumOf(sumOf(headers.subspan(IPV4_ADDRESSES_AT)) +
                                             sumOf(protocolAndSize) + sumOf(payload));
        constexpr Checksum NONE{};
        constexpr Checksum ZERO{0xFF, 0xFF};
        return checksum == NONE ? ZERO : checksum; // 0 says that there is none
    }
} // namespace

void encodeHeader(const Route &route,
                  std::span<const std::uint8_t> payload,
                  std::span<std::uint8_t, HEADER_SIZE> out)
{
    Writer writer{out};
    writer.put(route.toMac);
    writer.put(route.fromMac);
    writer.put16(ETHERTYPE_IPV4);

    writer.put16(VERSION_AND_SERVICE);
    writer.put16(static_cast<std::uint16_t>(IPV4_SIZE + UDP_SIZE + payload.size()));
    writer.put16(0);
    writer.put16(DO_NOT_FRAGMENT);
    writer.put16(TTL_AND_PROTOCOL);
    writer.put16(0); // the checksum, below
    writer.put32(route.fromIpv4);
    writer.put32(route.toIpv4);

    writer.put16(route.fromPort);
    writer.put16(route.toPort);
    writer.put16(static_cast<std::uint16_t>(UDP_SIZE + payload.size()));
    writer.put16(0); // the checksum, below

    Writer{out.subspan(IPV4_CHECKSUM_AT)}.put(checksumOf(sumOf(out.subspan(IPV4_AT, IPV4_SIZE))));
    Writer{out.subspan(UDP_CHECKSUM_AT)}.put(udpChecksumOf(out, payload));
}

} // namespace quadrille::datalink::udpframe
