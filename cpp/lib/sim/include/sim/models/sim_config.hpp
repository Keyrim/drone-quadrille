#pragma once

#include "sim/constants/sim_timings.hpp"

#include <chrono>
#include <string>

namespace quadrille::sim
{

/** @brief The drone of Gazebo that SimManager joins, and how */
struct SimConfig
{
    std::string drone; ///< Its name in the world
    /** @brief The speed of a rotor at the command 1, in rad/s; the ESC does not start unless it is
     *         above 0 and finite */
    double maxRotorSpeed{0.0};
    /** @brief How long init() looks for Gazebo, in real time */
    std::chrono::milliseconds gazeboTimeout{GAZEBO_TIMEOUT};
};

} // namespace quadrille::sim
