#include "uart/utilities/usart_divider.hpp"

#include <algorithm>
#include <cstdint>

namespace quadrille::uart::usart
{
namespace
{
    /** @brief The bits of BRR that hold the fraction, for an oversampling by 8; the bit above them
     *         stays 0 (RM0090, 30.3.4) */
    constexpr std::uint32_t FRACTION_BY_8 = 0x7;
} // namespace

LineRate lineRate(std::uint32_t clockHz, std::uint32_t baud)
{
    const std::uint32_t divider = std::max((clockHz + baud / 2) / baud, MIN_DIVIDER);
    if (divider >= MIN_DIVIDER_BY_16)
    {
        return {.divider = divider, .oversamplesBy8 = false, .brr = divider};
    }
    return {.divider = divider,
            .oversamplesBy8 = true,
            .brr = ((divider & ~FRACTION_BY_8) << 1U) | (divider & FRACTION_BY_8)};
}

std::uint32_t actualBaud(std::uint32_t clockHz, std::uint32_t divider)
{
    return clockHz / divider;
}

} // namespace quadrille::uart::usart
