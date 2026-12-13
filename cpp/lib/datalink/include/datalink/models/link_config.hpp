#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/link_timing.hpp"

#include <cstddef>

namespace quadrille::datalink
{

class AbsLink;

/** @brief A link of a node, as its program gives it to DatalinkManager, and the times of its link
 *         layer */
struct LinkConfig
{
    AbsLink *link{nullptr}; ///< The transport; must outlive the manager
    LinkTiming timing{}; ///< The times of its link layer, consistent (LinkTiming::isConsistent())
    /** @brief The most DATA in flight to one neighbour on this link, 1 to MAX_WINDOW */
    std::size_t window{MAX_IN_FLIGHT_PER_NEIGHBOUR};
};

} // namespace quadrille::datalink
