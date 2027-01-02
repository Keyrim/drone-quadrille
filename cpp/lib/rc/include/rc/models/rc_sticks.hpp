#pragma once

namespace quadrille::rc
{

/** @brief Where the sticks of the pilot are, scaled: a measure, of which the last value counts */
struct RcSticks
{
    float roll{};     ///< The roll stick, from -1 to 1
    float pitch{};    ///< The pitch stick, from -1 to 1
    float yaw{};      ///< The yaw stick, from -1 to 1
    float throttle{}; ///< The throttle stick, from 0 to 1
};

} // namespace quadrille::rc
