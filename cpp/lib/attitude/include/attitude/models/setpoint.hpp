#pragma once

#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/rate_setpoint.hpp"

#include <variant>

namespace quadrille::attitude
{

/** @brief What is asked of the control: rates, or angles that ratesTowards() turns into rates; by
 *         default, rates of 0 with no throttle */
using Setpoint = std::variant<RateSetpoint, AngleSetpoint>;

} // namespace quadrille::attitude
