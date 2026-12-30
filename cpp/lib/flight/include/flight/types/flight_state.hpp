#pragma once

#include <cstdint>

namespace quadrille::flight
{

/** @brief Whether the drone is armed, and if not, whether the gesture of the pilot would arm it */
enum class FlightState : std::uint8_t
{
    NOT_READY, ///< Disarmed, and a condition of the arming is missing
    READY,     ///< Disarmed: the arm switch, put on, arms it, as long as nothing changes
    ARMED      ///< The motors are released
};

} // namespace quadrille::flight
