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
 *         of each group on. The samples are whole, placed in the ROWS_SIZE bytes of the records
 *         as SamplesPacker places them: a record holds part of a row when a row is over several
 *         records. A record is also complete, full or not, before a row that comes FLUSH_PERIOD
 *         or more after its first row, since the manager sends a record that old. Empty when no
 *         group is on
 */
[[nodiscard]] std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups,
                                                       std::size_t slots);

} // namespace quadrille::telemetry
