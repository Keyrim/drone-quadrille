#pragma once

#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "flight/constants/stick_rates.hpp"
#include "rc/models/rc_commands.hpp"

namespace quadrille::flight
{

/**
 * @brief Get the rate that a stick asks for: soft near its center, fast at its end
 * @param stick Where the stick is, from -1 to 1
 * @param rates The curve of its axis
 * @return The rate, in rad/s, of the sign of the stick
 */
[[nodiscard]] float rateOf(float stick, const StickRates &rates);

/**
 * @brief Get what the sticks ask of the control in acro
 * @param commands The commands of the pilot; the switches are not looked at
 * @return The rates, in the axes of the drone: the roll stick to the right takes its right side
 *         down, the pitch stick forward its nose down, the yaw stick to the right its nose to the
 *         right. The throttle, as it is
 */
[[nodiscard]] attitude::RateSetpoint setpointOf(const rc::RcCommands &commands);

/**
 * @brief Get what the sticks ask of the control in angle
 * @param commands The commands of the pilot; the switches are not looked at
 * @return The angles, of the signs of setpointOf(): in proportion to the sticks, up to MOST_ANGLE
 *         for the two together, which keep their direction. The rate of the yaw, that of acro, but
 *         around the vertical. The throttle, as it is
 */
[[nodiscard]] attitude::AngleSetpoint angleSetpointOf(const rc::RcCommands &commands);

} // namespace quadrille::flight
