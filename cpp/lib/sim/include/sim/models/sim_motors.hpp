#pragma once

#include <string>

namespace quadrille::sim
{

/** @brief Where the speeds of the rotors of a drone are sent; by default, nowhere */
struct SimMotors
{
    std::string topic;    ///< Of the speeds, one per rotor; empty when none is sent
    double maxSpeed{0.0}; ///< The speed of a rotor at the command 1, in rad/s; above 0 and finite
};

} // namespace quadrille::sim
