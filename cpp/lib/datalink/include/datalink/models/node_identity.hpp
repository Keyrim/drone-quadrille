#pragma once

#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a node is to the others: given by its program to datalink */
struct NodeIdentity
{
    NodeId id{};           ///< The identity of the node, unique in the system
    NodeType type{};       ///< The program that runs the node
    std::uint32_t start{}; ///< The start number, drawn at random at each start of the program
};

} // namespace quadrille::datalink
