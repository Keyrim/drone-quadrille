#include "datalink/esp32c3/hardware_identity.hpp"

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/hardware_identity.hpp"

#include <esp_err.h>
#include <esp_mac.h>
#include <esp_random.h>

#include <array>
#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

std::optional<NodeIdentity> readHardwareIdentity(NodeType type)
{
    std::array<std::uint8_t, MAC_BYTES> mac{};
    if (esp_efuse_mac_get_default(mac.data()) != ESP_OK)
    {
        return std::nullopt;
    }
    return NodeIdentity{.id = identityFromMac(mac), .type = type, .start = esp_random()};
}

} // namespace quadrille::datalink
