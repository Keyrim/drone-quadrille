#pragma once

#include "esc/models/esc_report.hpp"
#include "esc/types/esc_answer.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::esc
{

/** @brief The bytes of an answer of the ESC */
inline constexpr std::size_t ESC_ANSWER_SIZE{10};

/** @brief An answer judged, and what it gives */
struct DecodedEscAnswer
{
    EscAnswer answer{EscAnswer::NONE}; ///< How the answer was judged
    EscReport report{};                ///< The values of a VALID answer; zeros otherwise
};

/**
 * @brief The checksum of an answer: CRC-8 of polynomial 0x07, from 0
 * @param bytes The bytes summed
 * @return Their checksum
 */
[[nodiscard]] std::uint8_t escChecksumOf(std::span<const std::uint8_t> bytes);

/**
 * @brief Judges an answer, and reads its values
 * @details An answer is the temperature on one byte, then the voltage, the current, the consumption
 *          and the electrical speed on two bytes each, the most significant first, then the
 * checksum of the nine bytes before.
 * @param bytes The bytes received for one request, none included
 * @return The judgement, the first that applies of NONE, WRONG_SIZE, WRONG_CHECKSUM and ALL_ZERO,
 *         VALID otherwise; the report of a VALID answer
 */
[[nodiscard]] DecodedEscAnswer decodeEscAnswer(std::span<const std::uint8_t> bytes);

} // namespace quadrille::esc
