#pragma once

namespace quadrille::rc
{

/** @brief The commands of the pilot, scaled */
struct RcCommands
{
    float roll{};     ///< The roll stick, from -1 to 1
    float pitch{};    ///< The pitch stick, from -1 to 1
    float yaw{};      ///< The yaw stick, from -1 to 1
    float throttle{}; ///< The throttle stick, from 0 to 1
    bool armed{};     ///< The arm switch is on
    bool angle{};     ///< The mode switch asks for angle; else, for acro
};

} // namespace quadrille::rc
