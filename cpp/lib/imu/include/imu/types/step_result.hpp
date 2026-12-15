#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::imu
{

/** @brief How a step of the backend of an IMU ended */
enum class StepResult : std::uint8_t
{
    OK,           ///< The step succeeded
    NO_ANSWER,    ///< The chip did not answer on the bus
    WRONG_DEVICE, ///< The chip answered, but is not the expected one
    BUS_ERROR,    ///< The bus failed during the step
    BUS_STUCK     ///< The bus is held and could not be freed
};

/**
 * @brief The name of a step result, as it is written in the logs
 * @param result The result
 * @return "ok", "no answer", "wrong device", "bus error" or "bus stuck"
 */
[[nodiscard]] std::string_view stepResultName(StepResult result);

} // namespace quadrille::imu
