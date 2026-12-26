#pragma once

#include "sim/types/sticks_state.hpp"

namespace quadrille::sim
{

/** @brief The sticks of the pilot of a drone, and whether they are known */
struct Sticks
{
    SticksState state{SticksState::NO_RADIO}; ///< The sticks below are 0 unless it is RECEIVING
    float roll{};                             ///< From -1 to 1, to the right
    float pitch{};                            ///< From -1 to 1, forward
    float yaw{};                              ///< From -1 to 1, to the right
    float throttle{};                         ///< From 0 to 1, up

    /** @brief Whether two are the same */
    bool operator==(const Sticks &) const = default;
};

} // namespace quadrille::sim
