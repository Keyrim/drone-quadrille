#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::imu
{

/** @brief The state of the IMU, as the rest of the system sees it */
enum class ImuState : std::uint8_t
{
    STARTING,  ///< The IMU is probed and configured for the first time, until its first data ready
    MEASURING, ///< The IMU gives its samples: from the first data ready after its configuration
    LOST       ///< The IMU does not answer, or gives no data ready: probed again regularly
};

/**
 * @brief The name of a state, as it is written in the logs
 * @param state The state
 * @return "starting", "measuring" or "lost"
 */
[[nodiscard]] std::string_view imuStateName(ImuState state);

} // namespace quadrille::imu
