#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::attitude_estimation
{

/** @brief The state of the attitude, as the rest of the system sees it */
enum class AttitudeState : std::uint8_t
{
    STARTING, ///< No orientation yet: the IMU starts, or its first samples are gathered
    READY,    ///< The orientation is known
    LOST      ///< The IMU is lost, and the orientation with it
};

/**
 * @brief The name of a state, as it is written in the logs
 * @param state The state
 * @return "starting", "ready" or "lost"
 */
[[nodiscard]] std::string_view attitudeStateName(AttitudeState state);

} // namespace quadrille::attitude_estimation
