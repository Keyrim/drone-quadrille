#include "telemetry/services/samples_reader.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "utilities/varint.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The bits of a byte */
    constexpr unsigned BYTE_BITS = 8;

    /** @brief Read a varint of 32 bits; none when it is cut, or longer */
    std::optional<std::uint32_t> readNumber(std::span<const std::uint8_t> bytes,
                                            std::size_t &position)
    {
        std::uint64_t value = 0;
        if (detail::readVarint(bytes, position, value) != detail::VarintResult::OK ||
            value > std::numeric_limits<std::uint32_t>::max())
        {
            return std::nullopt;
        }
        return static_cast<std::uint32_t>(value);
    }

} // namespace

std::span<const std::int16_t> DecodedRow::countsOf(std::size_t group) const
{
    if (group >= MAX_GROUPS || (mask & (std::uint32_t{1} << group)) == 0U)
    {
        return {};
    }
    return std::span{counts}.subspan(first.at(group), channels.at(group));
}

SamplesReader::SamplesReader(std::span<const std::uint8_t> block,
                             std::span<const std::uint8_t> channelsOfGroup)
    : m_block(block),
      m_channelsOfGroup(channelsOfGroup)
{
    constexpr std::size_t FIXED_SIZE = 1 + sizeof(m_header.start);
    if (block.size() < FIXED_SIZE || block.size() > SAMPLE_BLOCK_SIZE ||
        block.front() != SAMPLE_BLOCK_FORMAT)
    {
        return;
    }
    SamplesPacker::Header header;
    for (std::size_t i = sizeof(header.start); i > 0; --i)
    {
        header.start = (header.start << BYTE_BITS) | block[i];
    }
    std::size_t position = FIXED_SIZE;
    const std::optional<std::uint32_t> config = readNumber(block, position);
    const std::optional<std::uint32_t> lost =
        config.has_value() ? readNumber(block, position) : std::nullopt;
    std::uint64_t firstTime = 0;
    if (!lost.has_value() ||
        detail::readVarint(block, position, firstTime) != detail::VarintResult::OK)
    {
        return;
    }
    header.config = *config;
    header.lost = *lost;
    m_header = header;
    m_timeUs = detail::unzigzag(firstTime);
    m_position = position;
    m_isValid = true;
}

bool SamplesReader::isValid() const
{
    return m_isValid;
}

const SamplesPacker::Header &SamplesReader::header() const
{
    return m_header;
}

SamplesReader::ReadResult SamplesReader::next(DecodedRow &row)
{
    if (!m_isValid)
    {
        m_isValid = true;
        m_position = m_block.size();
        return ReadResult::MALFORMED;
    }
    if (m_position >= m_block.size())
    {
        return ReadResult::END;
    }

    // After an error the reader is at the end: what follows cannot be told from garbage.
    std::size_t position = m_position;
    m_position = m_block.size();

    DecodedRow decoded;
    std::size_t used = 0; // the counts of the row read so far
    while (position < m_block.size())
    {
        const std::uint8_t head = m_block[position];
        const std::size_t group = head & (SAMPLE_TIME_FOLLOWS - 1U);
        const bool hasTime = (head & SAMPLE_TIME_FOLLOWS) != 0U;
        const std::uint32_t bit = std::uint32_t{1} << group;
        if (decoded.mask != 0U && (hasTime || (decoded.mask & bit) != 0U))
        {
            break; // of the next row
        }
        if (head >= 2U * SAMPLE_TIME_FOLLOWS)
        {
            return ReadResult::MALFORMED;
        }
        ++position;
        if (hasTime)
        {
            std::uint64_t delta = 0;
            if (detail::readVarint(m_block, position, delta) != detail::VarintResult::OK)
            {
                return ReadResult::MALFORMED;
            }
            m_timeUs =
                static_cast<std::int64_t>(static_cast<std::uint64_t>(m_timeUs) +
                                          static_cast<std::uint64_t>(detail::unzigzag(delta)));
        }
        const std::size_t channels =
            group < m_channelsOfGroup.size() ? m_channelsOfGroup[group] : 0;
        if (channels == 0 || channels > MAX_CHANNELS)
        {
            return ReadResult::UNKNOWN_GROUP;
        }
        if (position + (channels * CHANNEL_COUNT_SIZE) > m_block.size())
        {
            return ReadResult::MALFORMED;
        }
        decoded.mask |= bit;
        decoded.first.at(group) = static_cast<std::uint16_t>(used);
        decoded.channels.at(group) = static_cast<std::uint8_t>(channels);
        for (std::size_t channel = 0; channel < channels; ++channel)
        {
            const auto low = static_cast<std::uint16_t>(m_block[position]);
            const auto high = static_cast<std::uint16_t>(m_block[position + 1] << BYTE_BITS);
            decoded.counts.at(used++) = static_cast<std::int16_t>(low | high);
            position += CHANNEL_COUNT_SIZE;
        }
    }

    decoded.timeUs = m_timeUs;
    row = decoded;
    m_position = position;
    return ReadResult::OK;
}

} // namespace quadrille::telemetry
