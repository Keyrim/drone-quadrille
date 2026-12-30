#pragma once

#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_state.hpp"

#include <optional>

namespace quadrille::flight
{

/** @brief What flight tells: its state, and what is missing to arm; by default, that of a drone
 *         that has just started */
struct FlightData
{
    FlightState state{FlightState::NOT_READY}; ///< Whether the drone is armed, or ready to arm
    /** @brief The first condition missing; empty unless the state is NOT_READY */
    std::optional<ArmingCondition> missing{ArmingCondition::RADIO};

    /** @brief Whether two data say the same */
    bool operator==(const FlightData &) const = default;
};

} // namespace quadrille::flight
