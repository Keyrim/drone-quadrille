#include "telemetry/services/samples_packer.hpp"

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "utilities/varint.hpp"

#include <pb.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The bytes of the counts of a channel */
    constexpr std::size_t COUNT_SIZE = 2;

    /** @brief The bits of a byte */
    constexpr unsigned BYTE_BITS = 8;

    /** @brief The value of a byte */
    constexpr std::uint16_t BYTE_MASK = 0xFF;

    /** @brief The difference of two times, in microseconds, modulo 2^64 */
    std::int64_t difference(std::int64_t later, std::int64_t earlier)
    {
        return static_cast<std::int64_t>(static_cast<std::uint64_t>(later) -
                                         static_cast<std::uint64_t>(earlier));
    }

} // namespace

void SamplesPacker::begin(std::uint32_t start, std::uint32_t config)
{
    m_record = telemetry_Samples_init_zero;
    m_record.start = start;
    m_record.config = config;
    m_samples = 0;
    m_hasRow = false;
    m_rowOpen = false;
    m_mask = 0;
}

SamplesPacker::AddResult SamplesPacker::add(const QueuedSample &sample)
{
    const std::int64_t timeUs = sample.time.time_since_epoch().count();
    const std::uint32_t bit = 1U << sample.group;
    const std::size_t channels = std::min(sample.counts.size(), MAX_CHANNELS);
    const bool joins = m_rowOpen && m_rowTimeUs == timeUs && (m_mask & bit) == 0U;

    // The bytes of the row the sample joins or opens, with the sample in it.
    std::size_t rowSize = 0;
    if (joins)
    {
        const std::size_t dataSize = (m_countsUsed + channels) * COUNT_SIZE;
        rowSize = detail::varintSize(detail::zigzag(difference(m_rowTimeUs, m_previousTimeUs))) +
                  detail::varintSize(m_mask | bit) + dataSize;
    }
    else
    {
        const std::int64_t previous = m_rowOpen ? m_rowTimeUs : m_previousTimeUs;
        const std::int64_t delta = m_hasRow ? difference(timeUs, previous) : 0;
        rowSize = detail::varintSize(detail::zigzag(delta)) + detail::varintSize(bit) +
                  (channels * COUNT_SIZE);
    }

    if (joins)
    {
        if (m_record.rows.size + rowSize > ROWS_SIZE)
        {
            closeRow();
            return AddResult::FULL;
        }
    }
    else
    {
        closeRow();
        if (m_record.rows.size + rowSize > ROWS_SIZE)
        {
            return AddResult::FULL;
        }
        if (!m_hasRow)
        {
            m_record.first_time_us = timeUs;
            m_previousTimeUs = timeUs;
            m_hasRow = true;
        }
        m_rowOpen = true;
        m_rowTimeUs = timeUs;
        m_mask = 0;
        m_countsUsed = 0;
    }

    m_mask |= bit;
    m_channels.at(sample.group) = static_cast<std::uint8_t>(channels);
    m_first.at(sample.group) = static_cast<std::uint8_t>(m_countsUsed);
    // The row with the sample fits the record: its counts fit m_counts
    std::ranges::copy(sample.counts.first(channels),
                      std::span{m_counts}.subspan(m_countsUsed).begin());
    m_countsUsed += channels;
    ++m_samples;
    return AddResult::OK;
}

bool SamplesPacker::empty() const
{
    return m_samples == 0;
}

std::uint32_t SamplesPacker::samples() const
{
    return m_samples;
}

const telemetry_Samples &SamplesPacker::finish(std::uint32_t lost)
{
    closeRow();
    m_record.lost = lost;
    return m_record;
}

void SamplesPacker::closeRow()
{
    if (!m_rowOpen)
    {
        return;
    }
    const std::span<std::uint8_t> out{m_record.rows.bytes};
    std::size_t size = m_record.rows.size;
    detail::writeVarint(out, size, detail::zigzag(difference(m_rowTimeUs, m_previousTimeUs)));
    detail::writeVarint(out, size, m_mask);
    for (std::size_t group = 0; group < MAX_GROUPS; ++group)
    {
        if ((m_mask & (1U << group)) == 0U)
        {
            continue;
        }
        for (std::size_t channel = 0; channel < m_channels.at(group); ++channel)
        {
            const auto count = static_cast<std::uint16_t>(m_counts.at(m_first.at(group) + channel));
            out[size++] = static_cast<std::uint8_t>(count & BYTE_MASK);
            out[size++] = static_cast<std::uint8_t>(count >> BYTE_BITS);
        }
    }
    m_record.rows.size = static_cast<pb_size_t>(size);
    m_previousTimeUs = m_rowTimeUs;
    m_rowOpen = false;
    m_mask = 0;
}

} // namespace quadrille::telemetry
