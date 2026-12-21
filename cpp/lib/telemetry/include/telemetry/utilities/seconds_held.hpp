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
 * @brief Estimate the time of samples a cut of the link is held for
 * @param groups The groups that are on; a group at 0 Hz is not counted
 * @param slots The records the drone holds for a cut
 * @return The seconds the records hold, a row per period of the fastest group with one sample
 *         of each group on. A record holds the rows of its ROWS_SIZE bytes, with whole samples
 *         only, placed as SamplesPacker places them: part of a row when a row is over several
 *         records. Since the manager sends a record FLUSH_PERIOD old, it holds no more than the
 *         rows of that period, or one row when the period has less. Empty when no group is on
 */
[[nodiscard]] std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups,
                                                       std::size_t slots);

} // namespace quadrille::telemetry
