#pragma once

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief The result of readHardwareIdentity() */
enum class ReadIdentityResult : std::uint8_t
{
    OK,     ///< The identity is read
    NO_MAC, ///< The MAC address of the eFuse cannot be read
};

/**
 * @brief Read the identity of the Wi-Fi module from its hardware: the id from the MAC address of
 *        its eFuse, the start number from esp_random(). Call it once the Wi-Fi is started, so that
 *        esp_random() is truly random
 * @param type The type of the node
 * @param identity Where the identity is written, when the result is OK
 * @return OK, or NO_MAC when the MAC address cannot be read
 */
[[nodiscard]] ReadIdentityResult readHardwareIdentity(NodeType type, NodeIdentity &identity);

} // namespace quadrille::datalink
