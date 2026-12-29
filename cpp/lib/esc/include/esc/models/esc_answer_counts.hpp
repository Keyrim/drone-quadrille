#pragma once

#include "esc/models/esc_commands.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::esc
{

/** @brief The requests made to one output and the answers judged, since the start */
struct EscAnswerCounts
{
    std::uint32_t requests{};      ///< The requests made
    std::uint32_t valid{};         ///< The answers that gave a report
    std::uint32_t none{};          ///< The requests with no byte in answer
    std::uint32_t wrongSize{};     ///< The answers of a wrong size
    std::uint32_t wrongChecksum{}; ///< The answers of a wrong checksum
    std::uint32_t allZero{};       ///< The answers with every byte at 0
    std::size_t lastWrongSize{};   ///< The bytes of the last answer of a wrong size; 0 before one
};

/** @brief The counts of each output */
using EscCounts = std::array<EscAnswerCounts, ESC_OUTPUTS>;

} // namespace quadrille::esc
