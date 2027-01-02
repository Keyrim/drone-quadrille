#pragma once

namespace quadrille::rc
{

/** @brief What the pilot asks for by yes or no: a state, of which each change counts */
struct RcSwitches
{
    bool armed{};         ///< The arm switch is on
    bool angle{};         ///< The mode switch asks for angle; else, for acro
    bool isThrottleLow{}; ///< The throttle stick is under THROTTLE_LOW_LIMIT

    /** @brief Whether two ask for the same */
    bool operator==(const RcSwitches &) const = default;
};

} // namespace quadrille::rc
