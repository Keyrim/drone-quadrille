#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::baro
{

/** @brief How a step of the backend of a barometer ended */
enum class StepResult : std::uint8_t
{
    OK,           ///< The step succeeded
    NO_ANSWER,    ///< The chip did not answer on the bus
    WRONG_DEVICE, ///< The chip answered, but is not the expected one
    NOT_READY,    ///< The chip answered, but its NVM is not ready or in error
    NO_DATA,      ///< The chip holds no measurement: it was reset, or has not measured yet
    BUS_ERROR,    ///< The bus failed during the step
    BUS_STUCK     ///< The bus is held and could not be freed
};

/**
 * @brief The name of a step result, as it is written in the logs
 * @param result The result
 * @return "ok", "no answer", "wrong device", "not ready", "no data", "bus error" or "bus stuck"
 */
[[nodiscard]] std::string_view stepResultName(StepResult result);

} // namespace quadrille::baro
