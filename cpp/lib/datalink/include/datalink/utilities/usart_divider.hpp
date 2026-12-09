#pragma once

#include <cstdint>

namespace quadrille::datalink::usart
{

/**
 * @brief Computes BRR of a USART for an oversampling by 16: 16 times USARTDIV, mantissa and
 *        fraction together
 * @param clockHz The clock of the USART, in Hz
 * @param baud The baud wanted, not 0
 * @return clockHz / baud, rounded to the nearest
 */
[[nodiscard]] std::uint32_t divider(std::uint32_t clockHz, std::uint32_t baud);

/**
 * @brief Computes the baud a BRR really gives, for an oversampling by 16
 * @param clockHz The clock of the USART, in Hz
 * @param divider The value of BRR, not 0
 * @return clockHz / divider, rounded down
 */
[[nodiscard]] std::uint32_t actualBaud(std::uint32_t clockHz, std::uint32_t divider);

} // namespace quadrille::datalink::usart
