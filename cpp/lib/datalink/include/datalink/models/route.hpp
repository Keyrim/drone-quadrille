#pragma once

#include "datalink/types/neighbour.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief Where a node is reached from this one: a link, and a neighbour on it */
struct Route
{
    std::uint8_t link{};   ///< The index of the link layer, as LinkLayer::index() gives it
    Neighbour neighbour{}; ///< The neighbour on that link

    /**
     * @brief Compare two routes
     * @return True when both go through the same neighbour of the same link
     */
    bool operator==(const Route &) const = default;
};

} // namespace quadrille::datalink
