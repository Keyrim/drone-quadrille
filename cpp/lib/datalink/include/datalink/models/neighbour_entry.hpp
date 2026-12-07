#pragma once

#include "datalink/types/neighbour.hpp"
#include "datalink/types/neighbour_state.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What the link layer keeps of one neighbour of its link, in a place given by the program
 */
struct NeighbourEntry
{
    bool used{false};                             ///< The place holds a neighbour
    Neighbour address{};                          ///< The neighbour, as its link tells it
    NeighbourState state{NeighbourState::DOWN};   ///< Where the handshake is
    std::uint32_t start{};                        ///< The start number of its last greeting
    std::uint8_t nextId{};                        ///< The id of the next DATA sent to it
    time::TimePoint<time::SystemClock> lastHeard; ///< The last block that refreshed it
    time::TimePoint<time::SystemClock> lastSent;  ///< The last block sent to it, or when up
};

} // namespace quadrille::datalink
