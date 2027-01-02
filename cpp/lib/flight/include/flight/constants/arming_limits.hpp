#pragma once

// What arming asks of the attitude (docs/specs/scenarios/arming.md).
namespace quadrille::flight
{

/** @brief The tilt from which the drone is no longer level, in degrees: it does not arm */
inline constexpr float ARMING_TILT_LIMIT = 25.0F;

/** @brief The tilt under which a drone that was not level is again, in degrees: lower than the
 *         limit, so that a tilt that shakes around it does not change the answer at each turn */
inline constexpr float LEVEL_AGAIN_TILT = 23.0F;

} // namespace quadrille::flight
