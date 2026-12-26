#pragma once

// What the sticks ask for: the curve of each axis, and the most lean. TBD: tuned from the ground;
// blocked by params.
namespace quadrille::flight
{

/** @brief The curve of a stick: the rate it asks for near its center, and at its end */
struct StickRates
{
    float centre; ///< The slope near the center, in degrees/s for a whole travel
    float most;   ///< The rate at the end of the travel, in degrees/s
};

/** @brief The curve of the roll stick */
inline constexpr StickRates ROLL_RATES{.centre = 70.0F, .most = 670.0F};

/** @brief The curve of the pitch stick */
inline constexpr StickRates PITCH_RATES{.centre = 70.0F, .most = 670.0F};

/** @brief The curve of the yaw stick */
inline constexpr StickRates YAW_RATES{.centre = 70.0F, .most = 670.0F};

/** @brief In angle, the lean at the end of the roll and of the pitch sticks, together or alone, in
 *         degrees */
inline constexpr float MOST_ANGLE = 55.0F;

} // namespace quadrille::flight
