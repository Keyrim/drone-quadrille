#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/link_timing.hpp"

#include <cstddef>

namespace quadrille::datalink
{

class AbsBulkLink;
class AbsLink;

/** @brief A link of a node, as its program gives it to DatalinkManager, and its times */
struct LinkConfig
{
    AbsLink *link{nullptr}; ///< The transport; must outlive the manager
    /** @brief The side of the same transport that carries the bulk blocks, nullptr when it has
     *         none; must outlive the manager */
    AbsBulkLink *bulk{nullptr};
    LinkTiming timing{}; ///< Its times, consistent (LinkTiming::isConsistent())
    /** @brief The most DATA in flight to one neighbour on this link, 1 to MAX_WINDOW */
    std::size_t window{MAX_IN_FLIGHT_PER_NEIGHBOUR};
};

} // namespace quadrille::datalink
