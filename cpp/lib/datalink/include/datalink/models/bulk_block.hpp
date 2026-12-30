#pragma once

#include "datalink/types/node_id.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/** @brief A bulk block as its destination is given it */
struct BulkBlock
{
    NodeId origin{};       ///< The node that filled it
    std::uint32_t start{}; ///< The start number of the origin
    /** @brief The blocks of this start found lost for good since the one given before it: a node of
     *         the path let go of them, or restarted with them */
    std::uint32_t missing{};
    std::span<const std::uint8_t> payload; ///< Its bytes, valid only during the call
};

} // namespace quadrille::datalink
