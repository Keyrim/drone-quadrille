#include "motor/models/motor_config.hpp"

#include <limits>

namespace quadrille::motor
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the outputs and
// the curves

// The settings are checked when they are compiled: so are these tests
static_assert(isValid(MotorConfig{}));
static_assert(isValid({.order = {.frontRight = 3, .rearLeft = 1, .frontLeft = 0, .rearRight = 2},
                       .curve = 0.55F}));
// The ends of the range of the curve
static_assert(isValid({.curve = 0.0F}) && isValid({.curve = 1.0F}));
// An output used twice
static_assert(!isValid({.order = {
                            .frontRight = 1, .rearLeft = 1, .frontLeft = 2, .rearRight = 3}}));
// An output that does not exist
static_assert(!isValid({.order = {
                            .frontRight = 4, .rearLeft = 1, .frontLeft = 2, .rearRight = 3}}));
// A curve out of range, or not a number
static_assert(!isValid({.curve = -0.1F}) && !isValid({.curve = 1.1F}));
static_assert(!isValid({.curve = std::numeric_limits<float>::quiet_NaN()}));

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::motor
