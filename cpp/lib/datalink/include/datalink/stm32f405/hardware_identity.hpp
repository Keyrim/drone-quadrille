#pragma once

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief The result of drawRandomWord() */
enum class DrawResult : std::uint8_t
{
    OK,      ///< The word is drawn
    NO_WORD, ///< The RNG gave no word: a seed or a clock error, or no word in time
};

/** @brief The result of readHardwareIdentity() */
enum class ReadIdentityResult : std::uint8_t
{
    OK,              ///< The identity is read
    NO_START_NUMBER, ///< The RNG gave no word for the start number
};

/**
 * @brief Draw a word from the RNG of the STM32: the RNG is clocked by the 48 MHz of the PLL and
 *        enabled, the word is read, then the RNG is disabled and unclocked again
 * @param word Where the word is written, when the result is OK
 * @return OK, or NO_WORD when the RNG gave none
 */
[[nodiscard]] DrawResult drawRandomWord(std::uint32_t &word);

/**
 * @brief Read the identity of the flight controller board from its hardware: the id from the
 *        unique ID of the STM32, the start number from the RNG
 * @param type The type of the node
 * @param identity Where the identity is written, when the result is OK
 * @return OK, or NO_START_NUMBER when the RNG gave no word
 */
[[nodiscard]] ReadIdentityResult readHardwareIdentity(NodeType type, NodeIdentity &identity);

} // namespace quadrille::datalink
