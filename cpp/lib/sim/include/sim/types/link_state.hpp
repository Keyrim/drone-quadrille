#pragma once

#include <cstdint>

namespace quadrille::sim
{

/** @brief Where the link of a drone with Gazebo is, and why it was not made or has ended */
enum class LinkState : std::uint8_t
{
    JOINED,        ///< Gazebo waits for the drone at each step
    NOT_JOINED,    ///< Not made yet, or ended by the drone
    NO_GAZEBO,     ///< Not made: no Gazebo answered
    BUSY,          ///< Not made: another program holds the drone
    OTHER_VERSION, ///< Not made: the two ends do not speak the same version of the protocol
    WRONG_STEP,    ///< Not made: a step of the physics is not the period of the IMU
    FAILED,        ///< Not made, or ended: the system refused a socket, a message or a thread
    WORLD_RESET,   ///< Ended: the world was reset
    TOO_LATE,      ///< Ended: an answer of the drone did not come in time
    GAZEBO_GONE    ///< Ended: Gazebo is gone
};

} // namespace quadrille::sim
