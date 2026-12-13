#pragma once

#include "datalink/types/node_id.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/** @brief The number of bytes of a MAC address */
inline constexpr std::size_t MAC_BYTES = 6;

/** @brief The number of 32-bit words of the unique ID of a microcontroller */
inline constexpr std::size_t UNIQUE_ID_WORDS = 3;

/**
 * @brief Makes the identity of a node from the unique ID of its microcontroller: the 64-bit
 *        FNV-1a of the 12 bytes of the three words, each word little-endian, the first word first
 * @param words The three words of the unique ID
 * @return The identity
 */
[[nodiscard]] NodeId identityFromUniqueId(std::span<const std::uint32_t, UNIQUE_ID_WORDS> words);

/**
 * @brief Makes the identity of a node from its MAC address: the six bytes in the low 48 bits,
 *        the first byte the most significant, the high 16 bits zero
 * @param mac The six bytes of the MAC address
 * @return The identity
 */
[[nodiscard]] NodeId identityFromMac(std::span<const std::uint8_t, MAC_BYTES> mac);

} // namespace quadrille::datalink
