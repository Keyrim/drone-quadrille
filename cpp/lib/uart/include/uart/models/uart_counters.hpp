#pragma once

#include <cstdint>

namespace quadrille::uart
{

/** @brief What a USART counts of its line, since it started */
struct UartCounters
{
    std::uint32_t overruns{};   ///< Overruns of the USART: bytes lost before the DMA took them
    std::uint32_t lineErrors{}; ///< Bytes received with a framing or a noise error
    /** @brief Reads that found the receive ring lapped: bytes the DMA wrote over before its user
     *         read them, one count for a lap or more */
    std::uint32_t laps{};
};

} // namespace quadrille::uart
