#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What the method given a record of the reliable delivery answers: whether it took it */
enum class TakeResult : std::uint8_t
{
    OK,     ///< Taken: the record is acknowledged to its sender, and never given again
    NO_ROOM ///< Refused, as its owner has no room: the record comes back after RELIABLE_RETRY
};

} // namespace quadrille::datalink
