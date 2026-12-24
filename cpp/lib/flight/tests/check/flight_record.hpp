#pragma once

#include "esc/models/esc_commands.hpp"
#include "imu/models/vector3.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace quadrille::flight
{

/** @brief A value, at its time in Gazebo */
template <typename TValue>
struct Timed
{
    act::os::Clock::time_point time; ///< Its time
    TValue value;                    ///< The value
};

/** @brief Where the drone is in the world, in m */
struct Position
{
    double x{0}; ///< To the east
    double y{0}; ///< To the north
    double z{0}; ///< Up, from the ground
};

/** @brief A speed per rotor, in rad/s, without its direction */
using MotorSpeeds = std::array<double, esc::ESC_OUTPUTS>;

/** @brief What was seen of a scripted flight, each list in the order of its times */
struct FlightRecord
{
    /** @brief When each phase was first given to rc, then when the last one ended; a phase over
     *         before a frame came has the time of the next one */
    std::vector<act::os::Clock::time_point> phases;
    std::vector<Timed<imu::Vector3>> rates;   ///< Those of attitude, in rad/s
    std::vector<Timed<MotorSpeeds>> commands; ///< The speeds asked of the rotors
    std::vector<Timed<MotorSpeeds>> rotors;   ///< The speeds of the rotors
    std::vector<Timed<Position>> positions;   ///< Those of the drone
    std::uint32_t missingSamples{0};          ///< Of the IMU, those that never came
    std::uint32_t overwrittenSamples{0};      ///< Of the IMU, those lost before attitude
};

} // namespace quadrille::flight
