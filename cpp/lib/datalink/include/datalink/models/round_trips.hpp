#pragma once

#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief The round trips measured by a link layer: a DATA sent, to its ACK received */
struct RoundTrips
{
    std::uint32_t count{};     ///< How many round trips were measured
    time::Duration total{};    ///< Their sum, to give their mean
    time::Duration shortest{}; ///< The shortest, 0 while count is 0
    time::Duration longest{};  ///< The longest, 0 while count is 0
};

} // namespace quadrille::datalink
