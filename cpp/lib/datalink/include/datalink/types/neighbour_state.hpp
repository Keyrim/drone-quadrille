#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief Where the link layer is with a neighbour */
enum class NeighbourState : std::uint8_t
{
    DOWN, ///< No handshake yet, or lost: only HELLO, HELLO_ACK and BEACON are taken from it
    /** @brief Heard by its beacon, or put down by its NACK, sent a HELLO, no answer yet: as DOWN,
     *         but its frames get no NACK, and its place is kept for neighbourLostAfter after its
     *         last HELLO */
    GREETED,
    UP,          ///< Greeted with the same version: frames are exchanged
    INCOMPATIBLE ///< Greeted with another version of the protocol: only HELLO is exchanged
};

} // namespace quadrille::datalink
