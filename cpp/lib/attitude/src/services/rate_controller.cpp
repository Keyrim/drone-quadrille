#include "attitude/services/rate_controller.hpp"

#include "attitude/constants/control_settings.hpp"
#include "attitude/models/control_terms.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/utilities/mix.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>

namespace quadrille::attitude
{

namespace
{

    /** @brief The time constant of the filter of the derivative, in seconds */
    constexpr float DERIVATIVE_LAG = 1.0F / (2.0F * std::numbers::pi_v<float> * DERIVATIVE_CUTOFF);

    /** @brief The time constant of the filter of the setpoint, in seconds */
    constexpr float SETPOINT_LAG = 1.0F / (2.0F * std::numbers::pi_v<float> * SETPOINT_CUTOFF);

    /** @brief Whether a setpoint can be calculated with */
    bool isFinite(const RateSetpoint &setpoint)
    {
        return std::isfinite(norm(setpoint.rate)) && std::isfinite(setpoint.throttle);
    }

    /** @brief A vector whose components are each multiplied by the gain of their axis */
    imu::Vector3 amplified(const imu::Vector3 &gains, const imu::Vector3 &vector)
    {
        return {.x = gains.x * vector.x, .y = gains.y * vector.y, .z = gains.z * vector.z};
    }

    /** @brief A vector whose components are each held within MOST_INTEGRAL, on either side */
    imu::Vector3 held(const imu::Vector3 &integral)
    {
        return {.x = std::clamp(integral.x, -MOST_INTEGRAL, MOST_INTEGRAL),
                .y = std::clamp(integral.y, -MOST_INTEGRAL, MOST_INTEGRAL),
                .z = std::clamp(integral.z, -MOST_INTEGRAL, MOST_INTEGRAL)};
    }

    /** @brief The share of an error that the integral takes, by how far the setpoint is from the
     *         one filtered: all of it at 0, none from FAST_MOVE on */
    float shareOf(float move)
    {
        return std::max(0.0F, 1.0F - (std::fabs(move) / FAST_MOVE));
    }

} // namespace

RateController::RateController(motor::MotorSpin spin)
    : m_motorSpin(spin)
{
}

bool RateController::init()
{
    reset();
    return true;
}

void RateController::reset()
{
    m_memory = {};
}

bool RateController::hasTakenOff() const
{
    return m_memory.hasTakenOff;
}

const ControlTerms &RateController::terms() const
{
    return m_memory.terms;
}

motor::MotorThrusts RateController::update(const RateSetpoint &setpoint,
                                           const imu::Vector3 &rate,
                                           act::os::Clock::time_point time,
                                           bool mayBeLanded)
{
    const RateSetpoint wanted = isFinite(setpoint) ? setpoint : RateSetpoint{};
    const imu::Vector3 error = addScaled(wanted.rate, -1.0F, rate);
    m_memory.hasTakenOff = m_memory.hasTakenOff || wanted.throttle > TAKE_OFF_THROTTLE;

    if (m_memory.time.has_value() && time > *m_memory.time)
    {
        // A measure, not a timeout: the span that the rate changed in.
        const float span =
            std::chrono::duration<float>(std::min(time - *m_memory.time, MOST_CONTROL_SPAN))
                .count();
        m_memory.setpoint = addScaled(m_memory.setpoint,
                                      span / (SETPOINT_LAG + span),
                                      addScaled(wanted.rate, -1.0F, m_memory.setpoint));
        // The drag that the integral holds against comes from the same side of the room while the
        // drone yaws. A roll and a pitch leave its torque as it is.
        m_memory.integral =
            rotate(fromRotation({.x = 0.0F, .y = 0.0F, .z = -span * rate.z}), m_memory.integral);
        if (mayBeLanded)
        {
            m_memory.integral =
                addScaled({}, LANDED_FADE / (LANDED_FADE + span), m_memory.integral);
        }
        else if (m_memory.hasTakenOff && !m_memory.wasReduced)
        {
            const imu::Vector3 move = addScaled(wanted.rate, -1.0F, m_memory.setpoint);
            const imu::Vector3 shares{.x = shareOf(move.x),
                                      .y = shareOf(move.y),
                                      .z = shareOf(move.z)};
            m_memory.integral = addScaled(m_memory.integral,
                                          span,
                                          amplified(shares, amplified(INTEGRAL_GAINS, error)));
        }
        m_memory.integral = held(m_memory.integral);
        // A filter of the first order on change / span, with no division by a short span.
        const imu::Vector3 change = addScaled(rate, -1.0F, m_memory.rate);
        m_memory.derivative = addScaled(m_memory.derivative,
                                        1.0F / (DERIVATIVE_LAG + span),
                                        addScaled(change, -span, m_memory.derivative));
    }
    else if (!m_memory.time.has_value())
    {
        m_memory.setpoint = wanted.rate;
    }
    m_memory.time = time;
    m_memory.rate = rate;

    ControlTerms &terms = m_memory.terms;
    terms.proportional = amplified(PROPORTIONAL_GAINS, error);
    terms.integral = m_memory.integral;
    terms.derivative = addScaled({}, -1.0F, amplified(DERIVATIVE_GAINS, m_memory.derivative));
    const imu::Vector3 pushed = addScaled(terms.integral, 1.0F, terms.proportional);
    const imu::Vector3 damped = addScaled(pushed, 1.0F, terms.derivative);
    const imu::Vector3 spin{.x = rate.y * rate.z, .y = rate.z * rate.x, .z = rate.x * rate.y};
    const MixResult result =
        mix(wanted.throttle, addScaled(damped, 1.0F, amplified(SPIN_GAINS, spin)), m_motorSpin);
    m_memory.wasReduced = result.isReduced;
    return result.thrusts;
}

} // namespace quadrille::attitude
