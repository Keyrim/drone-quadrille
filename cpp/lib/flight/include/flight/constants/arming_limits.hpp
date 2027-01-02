#pragma once

// What arming asks of the attitude (docs/specs/scenarios/arming.md).
namespace quadrille::flight
{

/** @brief The tilt under which the drone arms, in degrees; not at the limit itself */
inline constexpr float ARMING_TILT_LIMIT = 25.0F;

} // namespace quadrille::flight
