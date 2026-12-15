#pragma once

#include <cstdint>

namespace quadrille::uart
{

/** @brief What a USART counts of its line, since it started */
struct UartCounters
{
    std::uint32_t overruns{};   ///< Overruns of the USART: bytes lost before the DMA took them
    std::uint32_t lineErrors{}; ///< Bytes received with a framing or a noise error
};

} // namespace quadrille::uart
