#include "datalink/utilities/hardware_identity.hpp"

#include "datalink/types/node_id.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

namespace
{
    constexpr std::uint64_t FNV_OFFSET_BASIS = 0xcbf29ce484222325ULL;
    constexpr std::uint64_t FNV_PRIME = 0x100000001b3ULL;
    constexpr unsigned BITS_PER_BYTE = 8;
    constexpr std::size_t BYTES_PER_WORD = 4;
    constexpr std::uint32_t BYTE_MASK = 0xFFU;
} // namespace

NodeId identityFromUniqueId(std::span<const std::uint32_t, UNIQUE_ID_WORDS> words)
{
    std::uint64_t hash = FNV_OFFSET_BASIS;
    for (const std::uint32_t word : words)
    {
        for (std::size_t index = 0; index < BYTES_PER_WORD; ++index)
        {
            hash ^= (word >> (BITS_PER_BYTE * index)) & BYTE_MASK;
            hash *= FNV_PRIME;
        }
    }
    return hash;
}

NodeId identityFromMac(std::span<const std::uint8_t, MAC_BYTES> mac)
{
    std::uint64_t identity = 0;
    for (const std::uint8_t byte : mac)
    {
        identity = (identity << BITS_PER_BYTE) | byte;
    }
    return identity;
}

} // namespace quadrille::datalink
