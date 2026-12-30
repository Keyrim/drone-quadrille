#include "telemetry/services/samples_packer.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "utilities/varint.hpp"

#include <act_os/clock.hpp>

#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    constexpr unsigned BYTE_BITS = 8;

    /** @brief The difference of two times, in microseconds, modulo 2^64 */
    std::int64_t difference(std::int64_t later, std::int64_t earlier)
    {
        return static_cast<std::int64_t>(static_cast<std::uint64_t>(later) -
                                         static_cast<std::uint64_t>(earlier));
    }

} // namespace

void SamplesPacker::open(std::span<std::uint8_t> place, const Header &header)
{
    assert(place.size() >= SAMPLE_BLOCK_SIZE);
    m_place = place.first(SAMPLE_BLOCK_SIZE);
    m_size = 0;
    m_hasSample = false;
    m_place[m_size++] = SAMPLE_BLOCK_FORMAT;
    for (unsigned shift = 0; shift < BYTE_BITS * sizeof(header.start); shift += BYTE_BITS)
    {
        m_place[m_size++] = static_cast<std::uint8_t>(header.start >> shift);
    }
    detail::writeVarint(m_place, m_size, header.config);
    detail::writeVarint(m_place, m_size, header.lost);
}

std::span<std::byte> SamplesPacker::add(act::os::Clock::time_point time,
                                        std::uint8_t group,
                                        std::size_t channels)
{
    const std::int64_t timeUs =
        std::chrono::duration_cast<std::chrono::microseconds>(time.time_since_epoch()).count();
    const std::size_t countsSize = channels * CHANNEL_COUNT_SIZE;
    if (!m_hasSample)
    {
        // The largest header leaves room for the widest sample (SAMPLE_BLOCK_SIZE).
        detail::writeVarint(m_place, m_size, detail::zigzag(timeUs));
        m_place[m_size++] = group;
        m_hasSample = true;
    }
    else if (timeUs == m_timeUs)
    {
        if (m_size + 1 + countsSize > m_place.size())
        {
            return {};
        }
        m_place[m_size++] = group;
    }
    else
    {
        const std::uint64_t delta = detail::zigzag(difference(timeUs, m_timeUs));
        if (m_size + 1 + detail::varintSize(delta) + countsSize > m_place.size())
        {
            return {};
        }
        m_place[m_size++] = static_cast<std::uint8_t>(group | SAMPLE_TIME_FOLLOWS);
        detail::writeVarint(m_place, m_size, delta);
    }
    m_timeUs = timeUs;
    const std::span<std::uint8_t> counts = m_place.subspan(m_size, countsSize);
    m_size += countsSize;
    return std::as_writable_bytes(counts);
}

bool SamplesPacker::isOpen() const
{
    return !m_place.empty();
}

std::size_t SamplesPacker::close()
{
    m_place = {};
    return m_hasSample ? m_size : 0;
}

} // namespace quadrille::telemetry
