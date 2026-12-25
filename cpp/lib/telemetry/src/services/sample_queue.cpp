#include "telemetry/services/sample_queue.hpp"

#include "telemetry/models/queued_sample.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The halfwords of a time */
    constexpr std::size_t TIME_WORDS = sizeof(act::os::Clock::rep) / sizeof(std::int16_t);

    /** @brief The halfwords of a sample before its counts: its time, then its group, in the low
     *         byte of one halfword, and its channels, in the high byte */
    constexpr std::size_t HEADER_WORDS = TIME_WORDS + 1;

    static_assert(HEADER_WORDS * sizeof(std::int16_t) == SampleQueue::HEADER_SIZE);

    /** @brief The bits of a byte */
    constexpr unsigned BYTE_BITS = 8;

    /** @brief The value of a byte */
    constexpr unsigned BYTE_MASK = 0xFF;

    /** @brief A time, as the halfwords of the queue hold it */
    using TimeWords = std::array<std::int16_t, TIME_WORDS>;

} // namespace

SampleQueue::SampleQueue(std::span<std::int16_t> words)
    : m_words(words.data()),
      m_capacity(static_cast<std::uint16_t>(
          std::min<std::size_t>(words.size(), std::numeric_limits<std::uint16_t>::max())))
{
}

std::span<std::int16_t> SampleQueue::add(act::os::Clock::time_point time,
                                         std::uint8_t group,
                                         std::uint8_t channels)
{
    const std::size_t size = HEADER_WORDS + channels;
    if (size > std::size_t{m_capacity} - m_size)
    {
        return {};
    }
    const std::span<std::int16_t> sample = std::span{m_words, m_capacity}.subspan(m_size, size);
    const auto words = std::bit_cast<TimeWords>(time.time_since_epoch().count());
    std::ranges::copy(words, sample.begin());
    sample[TIME_WORDS] = static_cast<std::int16_t>(
        static_cast<std::uint16_t>(group | (static_cast<unsigned>(channels) << BYTE_BITS)));
    m_size = static_cast<std::uint16_t>(m_size + size);
    return sample.subspan(HEADER_WORDS);
}

std::optional<QueuedSample> SampleQueue::next(std::size_t &position) const
{
    if (position >= m_size)
    {
        return std::nullopt;
    }
    const std::span<const std::int16_t> sample = std::span{m_words, m_size}.subspan(position);
    TimeWords words{};
    std::ranges::copy(sample.first<TIME_WORDS>(), words.begin());
    const auto named = static_cast<std::uint16_t>(sample[TIME_WORDS]);
    const std::size_t channels = named >> BYTE_BITS;
    position += HEADER_WORDS + channels;
    return QueuedSample{.time = act::os::Clock::time_point{act::os::Clock::duration{
                            std::bit_cast<act::os::Clock::rep>(words)}},
                        .group = static_cast<std::uint8_t>(named & BYTE_MASK),
                        .counts = sample.subspan(HEADER_WORDS, channels)};
}

void SampleQueue::clear()
{
    m_size = 0;
}

} // namespace quadrille::telemetry
