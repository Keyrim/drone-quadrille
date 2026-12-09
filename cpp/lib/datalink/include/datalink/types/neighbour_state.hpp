#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief Where the link layer is with a neighbour */
enum class NeighbourState : std::uint8_t
{
    DOWN,        ///< No handshake yet, or lost: only HELLO and HELLO_ACK are taken from it
    UP,          ///< Greeted with the same version: frames are exchanged
    INCOMPATIBLE ///< Greeted with another version of the protocol: only HELLO is exchanged
};

} // namespace quadrille::datalink
