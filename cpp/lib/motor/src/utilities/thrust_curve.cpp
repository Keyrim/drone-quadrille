#include "motor/utilities/thrust_curve.hpp"

#include <algorithm>
#include <cmath>

namespace quadrille::motor
{

float commandFor(float thrust, float curve)
{
    // The ends, exact on every curve. A NaN is neither, and comes out of the formula as a NaN
    if (thrust <= 0.0F)
    {
        return 0.0F;
    }
    if (thrust >= 1.0F)
    {
        return 1.0F;
    }
    // The root of thrust = (1 - curve) * command + curve * command^2, written so that it keeps its
    // digits near a curve of 0, and divides by nothing that can be 0 there
    const float linear = 1.0F - curve;
    // The 2 and the 4 are those of the formula
    // NOLINTNEXTLINE(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)
    const float command =
        (2.0F * thrust) / (linear + std::sqrt((linear * linear) + (4.0F * curve * thrust)));
    // The rounding can give one step above 1. In this order, a NaN comes out as it is
    return std::min(command, 1.0F);
}

} // namespace quadrille::motor
