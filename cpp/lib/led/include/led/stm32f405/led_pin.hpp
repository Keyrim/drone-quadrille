#pragma once

#include <cstdint>

namespace quadrille::led
{

/** @brief A pin of the flight controller board that has a LED, lit by a high level */
enum class LedPin : std::uint8_t
{
    PC13, ///< LED1 of the schematic
    PC14  ///< LED2 of the schematic
};

} // namespace quadrille::led
