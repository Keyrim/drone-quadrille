#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief The identity of a node: from its hardware on a board, at random on the laptop */
using NodeId = std::uint64_t;

} // namespace quadrille::datalink
