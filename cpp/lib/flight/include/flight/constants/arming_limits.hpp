#pragma once

// What arming asks of the sticks and of the attitude (docs/specs/scenarios/arming.md).
namespace quadrille::flight
{

/** @brief The throttle under which the drone arms, from 0 to 1; not at the limit itself */
inline constexpr float ARMING_THROTTLE_LIMIT = 0.05F;

/** @brief The tilt under which the drone arms, in degrees; not at the limit itself */
inline constexpr float ARMING_TILT_LIMIT = 25.0F;

} // namespace quadrille::flight
