#pragma once

#include "datalink/models/in_flight_frame.hpp"
#include "datalink/models/neighbour_entry.hpp"

#include <span>

namespace quadrille::datalink
{

/**
 * @brief The places a link layer works in, given by the program: its sizes are those of the
 *        memory of the node
 * @note The link layer owns the places while it lives, and empties them when it is made.
 */
struct LinkLayerStorage
{
    std::span<NeighbourEntry> neighbours; ///< One place per neighbour known at once
    std::span<InFlightFrame> inFlight;    ///< One place per DATA in flight, all neighbours together
};

} // namespace quadrille::datalink
