#pragma once

#include <cstdint>

namespace quadrille::uart::usart
{

/** @brief How a USART makes a baud rate: its divider, and the oversampling the divider needs */
struct LineRate
{
    std::uint32_t divider{}; ///< The clock of the USART over the baud rate, at least 8
    bool oversamplesBy8{};   ///< By 8, for a divider below 16; else by 16
    std::uint32_t brr{};     ///< The value of BRR for both
};

/** @brief The smallest divider of an oversampling by 16; below it, down to 8, it is by 8 */
constexpr std::uint32_t MIN_DIVIDER_BY_16 = 16;
/** @brief The smallest divider of a USART, by 8: the highest baud rate is its clock over it */
constexpr std::uint32_t MIN_DIVIDER = 8;

/**
 * @brief Computes how a USART makes a baud rate: oversampled by 16 when its clock allows it, which
 *        takes a noisy line best, else by 8
 * @param clockHz The clock of the USART, in Hz
 * @param baud The baud wanted, not 0
 * @return The rate the nearest to the one wanted; the highest, clockHz / 8, when it is above
 */
[[nodiscard]] LineRate lineRate(std::uint32_t clockHz, std::uint32_t baud);

/**
 * @brief Computes the baud a divider really gives
 * @param clockHz The clock of the USART, in Hz
 * @param divider The divider, not 0
 * @return clockHz / divider, rounded down
 */
[[nodiscard]] std::uint32_t actualBaud(std::uint32_t clockHz, std::uint32_t divider);

} // namespace quadrille::uart::usart
