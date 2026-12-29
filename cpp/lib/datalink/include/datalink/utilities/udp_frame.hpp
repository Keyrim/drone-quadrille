#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::udpframe
{

/** @brief The size of the headers before the payload of a UDP datagram in an Ethernet frame, in
 *         bytes: 14 of Ethernet, 20 of IPv4, 8 of UDP */
constexpr std::size_t HEADER_SIZE = 42;

/** @brief The size of a MAC address, in bytes */
constexpr std::size_t MAC_SIZE = 6;

/** @brief A MAC address, in the order of the network */
using MacAddress = std::array<std::uint8_t, MAC_SIZE>;

/** @brief Where the frames of one flow go, and where they come from */
struct Route
{
    MacAddress toMac{};       ///< The next hop
    MacAddress fromMac{};     ///< This node
    std::uint32_t toIpv4{};   ///< In host order
    std::uint32_t fromIpv4{}; ///< In host order
    std::uint16_t toPort{};
    std::uint16_t fromPort{};
};

/**
 * @brief Writes the headers of an Ethernet frame that carries one UDP datagram, never cut
 * @note The datagram has no UDP checksum, which IPv4 allows (RFC 768): what it carries has its own.
 * @param route Where it goes
 * @param payloadSize The size of the payload, which the caller puts behind the headers, in bytes
 * @param out The headers
 */
void encodeHeader(const Route &route,
                  std::size_t payloadSize,
                  std::span<std::uint8_t, HEADER_SIZE> out);

} // namespace quadrille::datalink::udpframe
