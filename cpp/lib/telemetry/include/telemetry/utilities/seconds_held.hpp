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
 * @return The seconds the records hold. The rows are one period of the fastest group apart,
 *         each with a sample of each group whose own rate has one due. The samples are whole,
 *         placed in the ROWS_SIZE bytes of the `slots` records as SamplesPacker places them: a
 *         record holds part of a row when a row is over several records. A record is also
 *         complete, full or not, before a row that comes FLUSH_PERIOD or more after its first
 *         row, since the manager sends a record that old. Only the whole rows count, unless not
 *         even the first is whole. Empty when no group is on
 * @note The figure is what the slots hold when the first row has every group, within about a
 *       tenth of what they hold on average
 */
[[nodiscard]] std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups,
                                                       std::size_t slots);

} // namespace quadrille::telemetry
