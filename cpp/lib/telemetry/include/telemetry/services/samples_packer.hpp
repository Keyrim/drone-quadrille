#pragma once

#include "telemetry/constants/telemetry_constants.hpp"

#include <act_os/clock.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief Writes samples in a block of samples, in the place given, each by one call
 *
 * A block is, with every number of several bytes little-endian:
 * - its header: the format (SAMPLE_BLOCK_FORMAT) on a byte, the start of the drone on four, then
 *   the number of the configuration and the samples lost just before the block, as varints, then
 *   the time of its first sample, in microseconds, as a zigzag varint;
 * - its samples, one after the other: a byte, the index of the group in its low bits, with
 *   SAMPLE_TIME_FOLLOWS when the sample has not the time of the one before; then, with that bit
 *   only, the time since the one before, as a zigzag varint; then the counts of the channels of the
 *   group, on two bytes each.
 *
 * SamplesReader reads it.
 * @note Pure logic, with no lock and no copy: the counts are written by the caller, in their place.
 */
class SamplesPacker
{
  public:
    /** @brief What a block says of all its samples */
    struct Header
    {
        std::uint32_t start{};  ///< The start of the drone
        std::uint32_t config{}; ///< The number of the configuration applied
        std::uint32_t lost{};   ///< The samples lost just before the block
    };

  public:
    /**
     * @brief Open a block
     * @param place Where it is written, of SAMPLE_BLOCK_SIZE bytes; must outlive the block
     * @param header What it says of its samples
     */
    void open(std::span<std::uint8_t> place, const Header &header);

    /**
     * @brief Add a sample to the block open
     * @param time The time of the sample
     * @param group The index of its group, below MAX_GROUPS
     * @param channels The channels of its group, 1 to MAX_CHANNELS
     * @return The place of its counts, two bytes per channel, for the caller to fill; empty when
     *         the block has no room for the sample, which is not in it: never so for the first
     */
    [[nodiscard]] std::span<std::byte> add(act::os::Clock::time_point time,
                                           std::uint8_t group,
                                           std::size_t channels);

    /** @brief Tell whether a block is open @return true from open() to close() */
    [[nodiscard]] bool isOpen() const;

    /** @brief Close the block @return Its size, in bytes; 0 when it has no sample */
    [[nodiscard]] std::size_t close();

  private:
    std::span<std::uint8_t> m_place; ///< Of the block open; empty when none is
    std::size_t m_size{};            ///< The bytes written
    bool m_hasSample{};              ///< A sample is in the block
    std::int64_t m_timeUs{};         ///< The time of the last sample
};

} // namespace quadrille::telemetry
