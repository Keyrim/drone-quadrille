#pragma once

#include "datalink/models/link_timing.hpp"

namespace quadrille::datalink
{

class AbsLink;

/** @brief A link of a node, as its program gives it to DatalinkManager, and the times of its link
 *         layer */
struct LinkConfig
{
    AbsLink *link{nullptr}; ///< The transport; must outlive the manager
    LinkTiming timing{}; ///< The times of its link layer, consistent (LinkTiming::isConsistent())
};

} // namespace quadrille::datalink
