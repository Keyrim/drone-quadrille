#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief A record of the ground delivery kept by its sender until the backend acknowledges it, in
 *        a place given by the program
 */
struct GroundRecordSlot
{
    bool used{false};       ///< The place holds a record
    bool sent{false};       ///< It was sent since it was pushed, or since the backend last appeared
    std::uint32_t number{}; ///< Its number, from 1
    time::TimePoint<time::SystemClock> lastSent;             ///< When it was sent last
    std::array<std::uint8_t, GROUND_PAYLOAD_SIZE> payload{}; ///< The encoded message
    std::size_t size{};                                      ///< How many bytes of payload are used
};

} // namespace quadrille::datalink
