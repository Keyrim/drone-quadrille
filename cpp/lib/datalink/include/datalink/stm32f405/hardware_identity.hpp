#pragma once

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

/**
 * @brief Draw a word from the RNG of the STM32: the RNG is clocked by the 48 MHz of the PLL and
 *        enabled, the word is read, then the RNG is disabled and unclocked again
 * @return The word, or std::nullopt when the RNG gave none: a seed or a clock error, or no word
 */
[[nodiscard]] std::optional<std::uint32_t> drawRandomWord();

/**
 * @brief Read the identity of the flight controller board from its hardware: the id from the
 *        unique ID of the STM32, the start number from the RNG
 * @param type The type of the node
 * @return The identity, or std::nullopt when the RNG gave no word
 */
[[nodiscard]] std::optional<NodeIdentity> readHardwareIdentity(NodeType type);

} // namespace quadrille::datalink
