#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/queued_sample.hpp"

#include <act_os/clock.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief The samples of the drone waiting to be packed, in the order they were added, each taking
 *        the size of its counts, in the words it is given
 * @note It takes no lock.
 */
class SampleQueue
{
  public:
    /** @brief The bytes a sample takes beside its counts: its time, its group, its channels */
    static constexpr std::size_t HEADER_SIZE = 10;

    // The group and the channels of a sample fit a byte each.
    static_assert(MAX_GROUPS <= std::numeric_limits<std::uint8_t>::max() &&
                  MAX_CHANNELS <= std::numeric_limits<std::uint8_t>::max());

  public:
    /**
     * @brief Constructor of an empty queue
     * @param words Where the samples are held, at most 65535 halfwords of them used; must outlive
     *        the queue
     */
    explicit SampleQueue(std::span<std::int16_t> words);

    /**
     * @brief Add a sample, its counts written by the caller
     * @param time The time of the sample, logical
     * @param group The index of its group
     * @param channels The channels of its group, at least 1
     * @return The place of its counts, `channels` of them; empty when the sample does not fit,
     *         the queue then unchanged
     */
    [[nodiscard]] std::span<std::int16_t> add(act::os::Clock::time_point time,
                                              std::uint8_t group,
                                              std::uint8_t channels);

    /**
     * @brief Read a sample
     * @param position Where to read, 0 for the first sample; moved to the sample after
     * @return The sample, valid until clear(); nothing at the end
     */
    [[nodiscard]] std::optional<QueuedSample> next(std::size_t &position) const;

    /** @brief Empty the queue */
    void clear();

  private:
    // In halfwords, so that the counts are aligned: for each sample, its time, its group and its
    // channels, then its counts. A pointer and two halfwords rather than a span and a size_t: 8
    // bytes on a board instead of 12.
    std::int16_t *m_words;
    std::uint16_t m_capacity; ///< The halfwords given
    std::uint16_t m_size{};   ///< The halfwords taken
};

} // namespace quadrille::telemetry
