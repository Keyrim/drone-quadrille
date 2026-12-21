#pragma once

#include "telemetry.pb.h"
#include "telemetry/linux/ground_config.hpp"

#include <cstdint>
#include <vector>

namespace quadrille::telemetry
{

/**
 * @brief Cut a configuration in the messages that carry it
 * @param config The configuration
 * @param number The number of the configuration, given to each part
 * @return The parts in order, CONFIG_ENTRIES_PER_PART entries each but the last; one empty part
 *         when there is no entry
 */
[[nodiscard]] std::vector<telemetry_Config> splitConfig(const GroundConfig &config,
                                                        std::uint32_t number);

} // namespace quadrille::telemetry
