#pragma once

#include <cstdint>

namespace quadrille::flight
{

/** @brief What the sticks ask the drone for while it flies */
enum class FlightMode : std::uint8_t
{
    ACRO, ///< Rates: the drone keeps the lean that it has once they are released
    ANGLE ///< Angles: the drone comes back level once they are released
};

} // namespace quadrille::flight
