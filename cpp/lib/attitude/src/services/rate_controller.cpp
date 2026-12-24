#include "attitude/services/rate_controller.hpp"

#include "attitude/constants/control_settings.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/utilities/mix.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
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

    /** @brief A value held within MOST_INTEGRAL, on either side */
    float held(float integral)
    {
        return std::clamp(integral, -MOST_INTEGRAL, MOST_INTEGRAL);
    }

} // namespace

bool RateController::init()
{
    reset();
    return true;
}

void RateController::reset()
{
    m_memory = {};
}

motor::MotorThrusts RateController::update(const RateSetpoint &setpoint,
                                           const imu::Vector3 &rate,
                                           act::os::Clock::time_point time)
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
        if (m_memory.hasTakenOff && !m_memory.wasReduced)
        {
            const imu::Vector3 integral =
                addScaled(m_memory.integral, span, amplified(INTEGRAL_GAINS, error));
            m_memory.integral = {.x = held(integral.x),
                                 .y = held(integral.y),
                                 .z = held(integral.z)};
        }
        // A filter of the first order on change / span, with no division by a short span.
        const imu::Vector3 change = addScaled(rate, -1.0F, m_memory.rate);
        m_memory.derivative = addScaled(m_memory.derivative,
                                        1.0F / (DERIVATIVE_LAG + span),
                                        addScaled(change, -span, m_memory.derivative));
    }
    m_memory.time = time;
    m_memory.rate = rate;

    const imu::Vector3 pushed =
        addScaled(m_memory.integral, 1.0F, amplified(PROPORTIONAL_GAINS, error));
    const MixResult result =
        mix(wanted.throttle,
            addScaled(pushed, -1.0F, amplified(DERIVATIVE_GAINS, m_memory.derivative)));
    m_memory.wasReduced = result.isReduced;
    return result.thrusts;
}

} // namespace quadrille::attitude
