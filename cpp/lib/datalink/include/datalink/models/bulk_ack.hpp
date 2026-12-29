#pragma once

#include "datalink/types/node_id.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a hop received of the bulk blocks of one start of a node */
struct BulkAck
{
    NodeId origin{};       ///< The node that filled the blocks
    std::uint32_t start{}; ///< Its start number
    std::uint32_t next{};  ///< The first number not received: those before it are
    std::uint64_t above{}; ///< Bit i: the number next + 1 + i is received
    std::uint8_t room{};   ///< The blocks the receiver has a place for now
};

} // namespace quadrille::datalink
