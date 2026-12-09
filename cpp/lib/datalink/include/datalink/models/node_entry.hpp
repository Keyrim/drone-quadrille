#pragma once

#include "datalink/models/route.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

/** @brief What a node knows of another node: one place of the node table */
struct NodeEntry
{
    bool used{false};                             ///< The place holds a node
    bool lost{false};                             ///< The node was not heard for LOST_AFTER
    NodeId id{};                                  ///< The identity of the node
    std::uint32_t start{};                        ///< The start number of the node
    NodeType type{};                              ///< The program of the node
    std::optional<time::Duration> displayOffset;  ///< The offset to the time shown, if known
    Route route{};                                ///< Through which it was last heard
    time::TimePoint<time::SystemClock> lastHeard; ///< When it was last heard
};

} // namespace quadrille::datalink
