#include "telemetry/services/config_assembler.hpp"

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/rate_entry.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{

ConfigAssembler::TakeResult ConfigAssembler::take(const telemetry_Config &part)
{
    if (part.parts == 0 || part.parts > MAX_PARTS || part.part >= part.parts ||
        part.entries_count > CONFIG_ENTRIES_PER_PART)
    {
        reset();
        return TakeResult::MALFORMED;
    }
    if (m_received == 0 || part.number != m_number || part.parts != m_parts)
    {
        reset();
        m_number = part.number;
        m_parts = part.parts;
    }
    m_held.at(part.part) = part;
    m_received |= 1U << part.part;
    if (m_received != (1U << m_parts) - 1U)
    {
        return TakeResult::OK;
    }
    if (!assemble())
    {
        reset();
        return TakeResult::MALFORMED;
    }
    return TakeResult::WHOLE;
}

std::uint32_t ConfigAssembler::number() const
{
    return m_number;
}

std::span<const RateEntry> ConfigAssembler::entries() const
{
    return {m_entries.data(), m_count};
}

void ConfigAssembler::reset()
{
    m_received = 0;
    m_parts = 0;
    m_count = 0;
}

bool ConfigAssembler::assemble()
{
    m_count = 0;
    for (std::size_t index = 0; index < m_parts; ++index)
    {
        const telemetry_Config &part = m_held.at(index);
        for (const telemetry_ConfigEntry &held : std::span{part.entries}.first(part.entries_count))
        {
            if (m_count >= MAX_CONFIG_ENTRIES)
            {
                return false;
            }
            const auto *end = std::ranges::find(held.path, '\0');
            m_entries.at(m_count) = RateEntry{
                .path = std::string_view{held.path, static_cast<std::size_t>(end - held.path)},
                .hz = held.rate_hz};
            ++m_count;
        }
    }
    return true;
}

} // namespace quadrille::telemetry
