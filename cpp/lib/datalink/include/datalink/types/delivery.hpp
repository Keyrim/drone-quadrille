#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief How the messages of a type are carried: fixed for the type, by the code that owns it */
enum class Delivery : std::uint8_t
{
    ACKED, ///< Kept and sent again until its neighbour acknowledges it
    NO_ACK ///< Sent once, lost if the link loses it
};

} // namespace quadrille::datalink
