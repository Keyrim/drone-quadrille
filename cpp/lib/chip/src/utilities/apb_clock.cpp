#include "chip/utilities/apb_clock.hpp"

#include <cstdint>

namespace quadrille::chip::apb
{

namespace
{

    /** @brief The value of PPRE from which its bus is divided: 0b100, divided by 2 */
    constexpr std::uint32_t PPRE_FIRST_DIVIDER = 4U;

    /** @brief Whether a prescaler divides its bus */
    constexpr bool divides(std::uint32_t ppre)
    {
        return ppre >= PPRE_FIRST_DIVIDER;
    }

} // namespace

std::uint32_t clockHz(std::uint32_t hclkHz, std::uint32_t ppre)
{
    if (!divides(ppre))
    {
        return hclkHz;
    }
    // HCLK divided by 2^(ppre - 3).
    return hclkHz >> (ppre - PPRE_FIRST_DIVIDER + 1U);
}

std::uint32_t timerClockHz(std::uint32_t hclkHz, std::uint32_t ppre)
{
    const std::uint32_t busHz = clockHz(hclkHz, ppre);
    return divides(ppre) ? busHz * 2U : busHz;
}

} // namespace quadrille::chip::apb
