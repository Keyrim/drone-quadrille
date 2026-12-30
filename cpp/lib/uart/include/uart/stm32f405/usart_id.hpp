#pragma once

#include <cstdint>

namespace quadrille::uart
{

/** @brief A USART of the flight controller board that a UsartPort drives */
enum class UsartId : std::uint8_t
{
    USART_1, ///< USART1
    USART_2, ///< USART2
    UART_4,  ///< UART4
};

} // namespace quadrille::uart
