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
    const bool whole = assemble();
    reset();
    return whole ? TakeResult::WHOLE : TakeResult::MALFORMED;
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
}

bool ConfigAssembler::assemble()
{
    std::size_t count = 0;
    for (std::size_t index = 0; index < m_parts; ++index)
    {
        const telemetry_Config &part = m_held.at(index);
        for (const telemetry_ConfigEntry &held : std::span{part.entries}.first(part.entries_count))
        {
            // Guards a change of the sizes: MAX_PARTS parts may then hold more entries than
            // the whole has places.
            if (count >= MAX_CONFIG_ENTRIES)
            {
                return false;
            }
            const auto *end = std::ranges::find(held.path, '\0');
            const std::size_t size = std::min(static_cast<std::size_t>(end - held.path), PATH_SIZE);
            std::array<char, PATH_SIZE + 1> &path = m_paths.at(count);
            std::copy_n(static_cast<const char *>(held.path), size, path.begin());
            path.at(size) = '\0';
            m_entries.at(count) =
                RateEntry{.path = std::string_view{path.data(), size}, .hz = held.rate_hz};
            ++count;
        }
    }
    m_count = count;
    return true;
}

} // namespace quadrille::telemetry
