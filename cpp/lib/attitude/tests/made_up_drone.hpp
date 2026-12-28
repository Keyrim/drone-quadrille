#pragma once

#include "attitude/models/rate_setpoint.hpp"
#include "attitude/services/rate_controller.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>

namespace quadrille::attitude
{

/** @brief What four thrusts ask around each axis of the drone, as a demand given to mix(), with the
 *         front right motor that turns counterclockwise */
inline imu::Vector3 demandOf(const motor::MotorThrusts &thrusts)
{
    constexpr float MOTORS = 4.0F;
    return {.x = (thrusts.rearLeft + thrusts.frontLeft - thrusts.frontRight - thrusts.rearRight) /
                 MOTORS,
            .y = (thrusts.rearLeft + thrusts.rearRight - thrusts.frontRight - thrusts.frontLeft) /
                 MOTORS,
            .z = (thrusts.frontLeft + thrusts.rearRight - thrusts.frontRight - thrusts.rearLeft) /
                 MOTORS};
}

/**
 * @brief A drone in the air that turns as its four thrusts make it, and gives the controller its
 *        true rate, at 1 kHz: the figures are those of the simulated drone
 *        (docs/architecture/components/sim.md)
 */
class MadeUpDrone
{
  public:
    /**
     * @brief Constructor: the drone is still, its rotors stopped
     * @param controller The controller tested; must outlive the drone
     * @param delay The samples between the one that thrusts were made from and the rotors that take
     *        them
     */
    MadeUpDrone(RateController &controller, std::size_t delay)
        : m_controller(controller),
          m_onTheirWay(delay)
    {
    }

    /**
     * @brief Give the controller a sample, then turn for the millisecond that follows
     * @param setpoint What is asked of the controller
     */
    void step(const RateSetpoint &setpoint)
    {
        m_time += std::chrono::milliseconds{1};
        m_thrusts = m_controller.update(setpoint, m_rate, m_time);
        m_onTheirWay.push_back(m_thrusts);
        turnRotors(m_onTheirWay.front());
        m_onTheirWay.pop_front();
        turnBody();
    }

    /**
     * @brief Make the steps of a time
     * @param samples How many
     * @param setpoint What is asked of the controller
     */
    void run(int samples, const RateSetpoint &setpoint)
    {
        for (int k = 0; k < samples; ++k)
        {
            step(setpoint);
        }
    }

    /** @return The true rate, in rad/s, in the axes of the drone */
    [[nodiscard]] imu::Vector3 rate() const
    {
        return m_rate;
    }

    /** @return The last thrusts of the controller */
    [[nodiscard]] motor::MotorThrusts thrusts() const
    {
        return m_thrusts;
    }

    /** @brief The torque against a turn around Z of 1 rad/s, in N.m, of the simulated drone:
     *         measured on its flights */
    static constexpr float YAW_FRICTION = 0.0057F;

    /** @brief That of this drone */
    float yawFriction{YAW_FRICTION};

  private:
    static constexpr float SPAN = 0.001F;       ///< Between two samples, in seconds
    static constexpr float ARM = 0.0795F;       ///< From the centre to a motor, along X and Y, in m
    static constexpr float MOST_THRUST = 12.0F; ///< Of a motor, in N
    static constexpr float MOMENT_CONSTANT = 0.013F; ///< The torque of a rotor for its thrust, in m
    static constexpr float SPEED_UP = 0.020F;        ///< The time constant of a rotor, in seconds
    static constexpr float SLOW_DOWN = 0.030F;       ///< The same, when it slows down
    static constexpr imu::Vector3 INERTIA{.x = 0.0018F, .y = 0.0022F, .z = 0.0036F}; ///< kg.m^2

    /** @brief Bring the speeds of the rotors towards those of the thrusts, for a sample */
    void turnRotors(const motor::MotorThrusts &wanted)
    {
        const std::array<float, 4> thrusts{wanted.frontRight,
                                           wanted.rearLeft,
                                           wanted.frontLeft,
                                           wanted.rearRight};
        for (std::size_t k = 0; k < thrusts.size(); ++k)
        {
            float &speed = m_speeds.at(k);
            const float gap = std::sqrt(thrusts.at(k)) - speed;
            speed += gap * (1.0F - std::exp(-SPAN / (gap > 0.0F ? SPEED_UP : SLOW_DOWN)));
        }
    }

    /** @brief Turn the drone by the thrusts of its rotors, for a sample */
    void turnBody()
    {
        std::array<float, 4> thrusts{};
        std::ranges::transform(m_speeds, thrusts.begin(), [](float speed) {
            return speed * speed;
        });
        const imu::Vector3 demand = demandOf({.frontRight = thrusts[0],
                                              .rearLeft = thrusts[1],
                                              .frontLeft = thrusts[2],
                                              .rearRight = thrusts[3]});
        const float together = 4.0F * MOST_THRUST;
        const imu::Vector3 momentum{.x = INERTIA.x * m_rate.x,
                                    .y = INERTIA.y * m_rate.y,
                                    .z = INERTIA.z * m_rate.z};
        const imu::Vector3 torque =
            addScaled({.x = together * ARM * demand.x,
                       .y = together * ARM * demand.y,
                       .z = (together * MOMENT_CONSTANT * demand.z) - (yawFriction * m_rate.z)},
                      -1.0F,
                      cross(m_rate, momentum));
        m_rate = addScaled(
            m_rate,
            SPAN,
            {.x = torque.x / INERTIA.x, .y = torque.y / INERTIA.y, .z = torque.z / INERTIA.z});
    }

    RateController &m_controller;
    act::os::Clock::time_point m_time{std::chrono::hours{1}};
    motor::MotorThrusts m_thrusts;
    std::deque<motor::MotorThrusts> m_onTheirWay; ///< Those that the rotors did not take yet
    /** @brief The speeds of the rotors, as shares of the highest, in the order of MotorThrusts */
    std::array<float, 4> m_speeds{};
    imu::Vector3 m_rate;
};

} // namespace quadrille::attitude
