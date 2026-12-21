#include "telemetry/linux/config_parts.hpp"

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/ground_config.hpp"

#include <pb.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::telemetry
{

std::vector<telemetry_Config> splitConfig(const GroundConfig &config, std::uint32_t number)
{
    const std::size_t count = config.entries.size();
    const std::size_t parts =
        std::max<std::size_t>(1, (count + CONFIG_ENTRIES_PER_PART - 1) / CONFIG_ENTRIES_PER_PART);
    std::vector<telemetry_Config> result(parts, telemetry_Config_init_zero);
    for (std::size_t part = 0; part < parts; ++part)
    {
        telemetry_Config &message = result.at(part);
        message.number = number;
        message.part = static_cast<std::uint32_t>(part);
        message.parts = static_cast<std::uint32_t>(parts);
        const std::size_t first = part * CONFIG_ENTRIES_PER_PART;
        const std::size_t last = std::min(count, first + CONFIG_ENTRIES_PER_PART);
        message.entries_count = static_cast<pb_size_t>(last - first);
        for (std::size_t i = first; i < last; ++i)
        {
            const GroundConfigEntry &entry = config.entries.at(i);
            telemetry_ConfigEntry &target = message.entries[i - first];
            // A path is checked before it gets here; one too long is cut, never overruns.
            const std::size_t size = std::min(entry.path.size(), PATH_SIZE);
            std::copy_n(entry.path.begin(), size, target.path);
            target.path[size] = '\0';
            target.rate_hz = entry.hz;
        }
    }
    return result;
}

} // namespace quadrille::telemetry
