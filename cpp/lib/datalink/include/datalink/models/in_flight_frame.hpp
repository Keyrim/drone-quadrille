#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/types/neighbour.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief A DATA sent and not yet acknowledged, kept to be sent again, in a place given by the
 *        program
 */
struct InFlightFrame
{
    bool used{false};                             ///< The place holds a frame
    Neighbour to{};                               ///< The neighbour it is sent to
    std::uint8_t id{};                            ///< Its id, the second byte of the block
    std::uint8_t sends{};                         ///< How many times it was sent
    time::TimePoint<time::SystemClock> firstSent; ///< When it was sent first
    time::TimePoint<time::SystemClock> lastSent;  ///< When it was sent last
    std::array<std::uint8_t, BLOCK_SIZE> block{}; ///< The block, as sent
    std::size_t size{};                           ///< How many bytes of block are used
};

} // namespace quadrille::datalink
