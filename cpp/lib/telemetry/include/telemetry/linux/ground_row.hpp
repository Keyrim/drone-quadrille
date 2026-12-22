#pragma once

#include <cstdint>
#include <map>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A row of one drone, as the ground holds it: the samples that share a time */
struct GroundRow
{
    std::int64_t timeUs{};  ///< The logical time of the row, in microseconds
    std::uint32_t config{}; ///< The number of the configuration its record was made under
    std::uint32_t lost{};   ///< The samples lost just before the row
    /** @brief The counts of the groups in the row, by index of group */
    std::map<std::uint8_t, std::vector<std::int16_t>> samples;
};

} // namespace quadrille::telemetry
