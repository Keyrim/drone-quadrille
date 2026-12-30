#pragma once

#include <cstdint>

namespace quadrille::power
{

/** @brief The state of the measure of the battery voltage */
enum class PowerState : std::uint8_t
{
    STARTING,  ///< From the start until the first round with a voltage
    MEASURING, ///< The rounds give a voltage
    LOST       ///< ROUNDS_BEFORE_LOSS rounds in a row gave none, after MEASURING
};

} // namespace quadrille::power
