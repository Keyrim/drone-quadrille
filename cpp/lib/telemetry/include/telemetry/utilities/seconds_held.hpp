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
};

/**
 * @brief Estimate the time of samples a cut of the link is held for
 * @param groups The groups that are on; a group at 0 Hz is not counted
 * @param slots The records the drone holds for a cut
 * @return The seconds the records hold: a row per period of the fastest group, of 3 bytes for its
 *         time and its mask and 2 per channel of the groups on. A record holds the rows that fit
 *         its ROWS_SIZE bytes, or the rows of FLUSH_PERIOD when they are fewer, since the
 *         manager sends a record that old; at least one row. Empty when no group is on
 */
[[nodiscard]] std::optional<float> estimateSecondsHeld(std::span<const GroupLoad> groups,
                                                       std::size_t slots);

} // namespace quadrille::telemetry
