#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/types/neighbour.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/** @brief A block as a link carries it */
struct Frame
{
    std::array<std::uint8_t, BLOCK_SIZE> bytes{}; ///< The encoded block
    std::size_t size{};                           ///< How many bytes of bytes are used
    Neighbour from{};    ///< The neighbour it came from; unused for a block to send
    std::uint8_t link{}; ///< The index of the link it came from; unused for a block to send
};

} // namespace quadrille::datalink
