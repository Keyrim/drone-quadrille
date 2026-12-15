#include "telemetry/services/samples_reader.hpp"

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "utilities/varint.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The bits of a byte */
    constexpr unsigned BYTE_BITS = 8;

} // namespace

SamplesReader::SamplesReader(const telemetry_Samples &record,
                             std::span<const std::uint8_t> channelsOfGroup)
    : m_record(record),
      m_channelsOfGroup(channelsOfGroup),
      m_timeUs(record.first_time_us)
{
}

SamplesReader::ReadResult SamplesReader::next(DecodedRow &row)
{
    const std::span<const std::uint8_t> bytes{m_record.rows.bytes, m_record.rows.size};
    if (m_position >= bytes.size())
    {
        return ReadResult::END;
    }

    // After an error the reader is at the end: what follows cannot be told from garbage.
    std::size_t position = m_position;
    m_position = bytes.size();

    std::uint64_t delta = 0;
    std::uint64_t mask = 0;
    if (detail::readVarint(bytes, position, delta) != detail::VarintResult::OK ||
        detail::readVarint(bytes, position, mask) != detail::VarintResult::OK ||
        mask > std::numeric_limits<std::uint32_t>::max())
    {
        return ReadResult::TRUNCATED;
    }

    const auto timeUs = static_cast<std::int64_t>(
        static_cast<std::uint64_t>(m_timeUs) + static_cast<std::uint64_t>(detail::unzigzag(delta)));
    DecodedRow decoded;
    decoded.timeUs = timeUs;
    decoded.mask = static_cast<std::uint32_t>(mask);
    for (std::size_t group = 0; group < MAX_GROUPS; ++group)
    {
        if ((mask & (std::uint64_t{1} << group)) == 0U)
        {
            continue;
        }
        const std::size_t channels =
            group < m_channelsOfGroup.size() ? m_channelsOfGroup[group] : 0;
        if (channels == 0 || channels > MAX_CHANNELS)
        {
            return ReadResult::UNKNOWN_GROUP;
        }
        if (position + (channels * 2) > bytes.size())
        {
            return ReadResult::TRUNCATED;
        }
        for (std::size_t channel = 0; channel < channels; ++channel)
        {
            const auto low = static_cast<std::uint16_t>(bytes[position]);
            const auto high = static_cast<std::uint16_t>(bytes[position + 1] << BYTE_BITS);
            decoded.counts.at(group).at(channel) = static_cast<std::int16_t>(low | high);
            position += 2;
        }
    }

    row = decoded;
    m_timeUs = timeUs;
    m_position = position;
    return ReadResult::OK;
}

} // namespace quadrille::telemetry
