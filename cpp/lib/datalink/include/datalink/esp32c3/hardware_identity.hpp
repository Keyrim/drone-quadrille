#pragma once

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"

#include <optional>

namespace quadrille::datalink
{

/**
 * @brief Read the identity of the Wi-Fi module from its hardware: the id from the MAC address of
 *        its eFuse, the start number from esp_random(). Call it once the Wi-Fi is started, so that
 *        esp_random() is truly random
 * @param type The type of the node
 * @return The identity, or std::nullopt when the MAC address cannot be read
 */
[[nodiscard]] std::optional<NodeIdentity> readHardwareIdentity(NodeType type);

} // namespace quadrille::datalink
