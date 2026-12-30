#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

/** @brief A group that is on, as the estimate of a cut sees it */
struct GroupLoad
{
    std::uint16_t hz;      ///< The rate applied to the group
    std::uint8_t channels; ///< Its channels
    std::uint8_t index;    ///< Its index, below MAX_GROUPS: its bit in the mask of a row
};

/**
 * @brief Estimate the time of samples the drone alone holds for a cut of the link
 * @param groups The groups that are on; a group at 0 Hz is not counted
 * @param blocks The blocks of samples the uplink holds
 * @return The seconds of samples. The uplink is behind once half its blocks wait
 *         (AbsTelemetryUplink::isBehind()): the first half leave after FLUSH_PERIOD at most, full
 * or not, the others full. Empty when no group is on
 * @note What the gateway holds comes on top, when the cut is after it.
 */
[[nodiscard]] std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups,
                                                       std::size_t blocks);

} // namespace quadrille::telemetry
