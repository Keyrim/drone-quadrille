#pragma once

#include "datalink/models/route.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

/** @brief What a node knows of another node: one place of the node table */
struct NodeEntry
{
    bool used{false};      ///< The place holds a node
    bool lost{false};      ///< The node was not heard for LOST_AFTER
    NodeId id{};           ///< The identity of the node
    std::uint32_t start{}; ///< The start number of the node
    NodeType type{};       ///< The program of the node
    std::optional<act::os::Clock::duration>
        displayOffset;                    ///< The offset to the time shown, if known
    Route route{};                        ///< Through which it was last heard
    act::os::Clock::time_point lastHeard; ///< When it was last heard
};

} // namespace quadrille::datalink
