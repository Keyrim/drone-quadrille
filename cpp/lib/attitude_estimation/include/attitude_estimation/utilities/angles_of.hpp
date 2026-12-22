#pragma once

#include "attitude_estimation/models/angles.hpp"
#include "attitude_estimation/models/quaternion.hpp"

namespace quadrille::attitude_estimation
{

/**
 * @brief Get the angles of an orientation, as a pilot says them
 * @param orientation The orientation, of norm 1
 * @return Its roll, its pitch and its heading
 */
[[nodiscard]] Angles anglesOf(const Quaternion &orientation);

} // namespace quadrille::attitude_estimation
