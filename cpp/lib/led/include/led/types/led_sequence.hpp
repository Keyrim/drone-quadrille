#pragma once

#include <cstdint>

namespace quadrille::led
{

/** @brief What a LED plays, again and again, by its shape: groups of flashes, a pause after each,
 *         or fast flashes with no group */
enum class LedSequence : std::uint8_t
{
    ONE_FLASH,     ///< One flash, a pause
    TWO_FLASHES,   ///< Two flashes, a pause
    THREE_FLASHES, ///< Three flashes, a pause
    FOUR_FLASHES,  ///< Four flashes, a pause
    FAST_FLASHES   ///< Short flashes, close to each other
};

} // namespace quadrille::led
