#include "telemetry/linux/start_stream.hpp"

#include "datalink/types/node_id.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/ground_row.hpp"
#include "telemetry/linux/start_info.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "telemetry/services/samples_reader.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace quadrille::telemetry
{

namespace
{

    /** @brief Get the text of a field of nanopb, which ends at its first NUL or its size */
    template <std::size_t SIZE>
    std::string textOf(const char (&field)[SIZE]) // NOLINT(*-avoid-c-arrays): a field of nanopb
    {
        const char *const end = std::ranges::find(field, '\0');
        return std::string{std::begin(field), end};
    }

} // namespace

StartStream::StartStream(diag::Logger &logger,
                         AbsTelemetryWriter &writer,
                         datalink::NodeId drone,
                         std::uint32_t start)
    : m_logger(logger),
      m_writer(writer),
      m_drone(drone),
      m_start(start),
      m_reorder(REORDER_WINDOW)
{
}

void StartStream::takeDescription(const telemetry_Description &description)
{
    if (m_state == State::CLOSED || !accept(description))
    {
        return;
    }
    keep(description);

    const std::size_t index = description.index;
    ConfigRates &rates = m_configs[description.config];
    if (rates.appliedHz.empty())
    {
        rates.appliedHz.assign(m_groups.size(), 0);
        rates.described.assign(m_groups.size(), false);
    }
    if (!rates.described.at(index))
    {
        rates.described.at(index) = true;
        rates.appliedHz.at(index) = static_cast<std::uint16_t>(description.applied_hz);
        ++rates.count;
    }
    advance();
}

void StartStream::keep(const telemetry_Description &part)
{
    std::optional<Group> &held = m_groups.at(part.index);
    if (!held.has_value())
    {
        Group made;
        made.info.path = textOf(part.path);
        made.info.naturalHz = static_cast<std::uint16_t>(part.natural_hz);
        made.info.appliedHz = static_cast<std::uint16_t>(part.applied_hz);
        made.info.channels.resize(part.channel_count);
        made.came.assign(part.channel_count, false);
        made.missing = part.channel_count;
        m_channels.at(part.index) = static_cast<std::uint8_t>(part.channel_count);
        held = std::move(made);
    }
    for (std::size_t i = 0; i < part.channels_count; ++i)
    {
        const std::size_t at = part.first_channel + i;
        if (held->came.at(at))
        {
            continue;
        }
        const telemetry_Channel &channel =
            part.channels[i]; // NOLINT(*-pro-bounds-constant-array-index)
        held->info.channels.at(at) = ChannelInfo{.name = textOf(channel.name),
                                                 .unit = textOf(channel.unit),
                                                 .scale = channel.scale,
                                                 .offset = channel.offset};
        held->came.at(at) = true;
        --held->missing;
    }
}

bool StartStream::accept(const telemetry_Description &description)
{
    if (description.groups == 0 || description.groups > MAX_GROUPS ||
        description.index >= description.groups || description.channels_count == 0 ||
        description.channels_count > CHANNELS_PER_PART || description.channel_count == 0 ||
        description.channel_count > MAX_CHANNELS ||
        description.first_channel + description.channels_count > description.channel_count)
    {
        m_logger.warning() << "description dropped: group " << description.index << " of "
                           << description.groups << " with " << description.channels_count
                           << " channels from " << description.first_channel << " of "
                           << description.channel_count << ", start " << m_start << " of node "
                           << m_drone;
        return false;
    }
    if (m_groups.empty())
    {
        m_groups.resize(description.groups);
    }
    else if (m_groups.size() != description.groups)
    {
        m_logger.warning() << "description dropped: " << description.groups
                           << " groups where the start " << m_start << " of node " << m_drone
                           << " has " << m_groups.size();
        return false;
    }
    const std::optional<Group> &held = m_groups.at(description.index);
    if (held.has_value() && (held->info.path != textOf(description.path) ||
                             held->info.channels.size() != description.channel_count))
    {
        m_logger.warning() << "description dropped: group " << description.index << ", "
                           << textOf(description.path) << " of " << description.channel_count
                           << " channels where " << held->info.path << " has "
                           << held->info.channels.size() << ", start " << m_start << " of node "
                           << m_drone;
        return false;
    }
    return true;
}

void StartStream::advance()
{
    if (m_state == State::WAITING && std::ranges::all_of(m_groups, [](const auto &group) {
            return group.has_value() && group->missing == 0;
        }))
    {
        open();
    }
    if (m_state == State::OPEN)
    {
        giveConfigs();
    }
}

void StartStream::open()
{
    StartInfo info;
    info.drone = m_drone;
    info.start = m_start;
    for (const auto &group : m_groups)
    {
        if (group.has_value())
        {
            info.groups.push_back(group->info);
        }
    }
    if (m_writer.open(info) != AbsTelemetryWriter::WriteResult::OK)
    {
        m_logger.error() << "cannot open the output of the start " << m_start << " of node "
                         << m_drone << ": its rows are dropped";
        m_state = State::FAILED;
        m_held.clear();
        return;
    }
    m_state = State::OPEN;
    giveConfigs();
    const std::vector<std::vector<std::uint8_t>> held = std::move(m_held);
    m_held.clear();
    for (const std::vector<std::uint8_t> &block : held)
    {
        decode(block);
    }
}

void StartStream::giveConfigs()
{
    for (auto &[config, rates] : m_configs)
    {
        if (!rates.given && rates.count == m_groups.size())
        {
            m_writer.onConfig(config, rates.appliedHz);
            rates.given = true;
        }
    }
}

void StartStream::takeSamples(std::span<const std::uint8_t> block)
{
    switch (m_state)
    {
        case State::WAITING:
            if (m_held.size() < MAX_HELD_BLOCKS)
            {
                m_held.emplace_back(block.begin(), block.end());
            }
            else
            {
                if (m_dropped == 0)
                {
                    m_logger.warning()
                        << "blocks of samples of the start " << m_start << " of node " << m_drone
                        << " dropped: no description after " << MAX_HELD_BLOCKS << " blocks";
                }
                ++m_dropped;
            }
            break;
        case State::OPEN:
            decode(block);
            break;
        case State::FAILED:
        case State::CLOSED:
            break;
    }
}

void StartStream::decode(std::span<const std::uint8_t> block)
{
    SamplesReader reader{block, m_channels};
    const SamplesPacker::Header header = reader.header();
    DecodedRow decoded;
    bool first = true;
    SamplesReader::ReadResult result = reader.next(decoded);
    while (result == SamplesReader::ReadResult::OK)
    {
        GroundRow row;
        row.timeUs = decoded.timeUs;
        row.config = header.config;
        if (first)
        {
            row.lost = header.lost + m_carriedLost;
            m_carriedLost = 0;
            first = false;
        }
        for (std::size_t group = 0; group < MAX_GROUPS; ++group)
        {
            if (((decoded.mask >> group) & 1U) != 0U)
            {
                const std::span<const std::int16_t> counts = decoded.countsOf(group);
                row.samples[static_cast<std::uint8_t>(group)].assign(counts.begin(), counts.end());
            }
        }
        m_reorder.add(std::move(row));
        result = reader.next(decoded);
    }
    if (result != SamplesReader::ReadResult::END && !m_loggedDecode)
    {
        m_logger.warning() << "a block of samples of the start " << m_start << " of node "
                           << m_drone << " does not decode: dropped from the row where it breaks";
        m_loggedDecode = true;
    }
    if (first)
    {
        // No row to carry them: the next block tells the samples lost
        m_carriedLost += header.lost;
    }
    write(m_reorder.takeReady());
}

void StartStream::write(const std::vector<GroundRow> &rows)
{
    for (const GroundRow &row : rows)
    {
        if (m_writer.write(row) != AbsTelemetryWriter::WriteResult::OK && !m_loggedWrite)
        {
            m_logger.error() << "cannot write a row of the start " << m_start << " of node "
                             << m_drone;
            m_loggedWrite = true;
        }
    }
}

void StartStream::writeHeld()
{
    if (m_state == State::OPEN)
    {
        write(m_reorder.takeAll());
    }
}

void StartStream::flush()
{
    if (m_state == State::CLOSED)
    {
        return;
    }
    if (m_state == State::OPEN)
    {
        write(m_reorder.takeAll());
        m_writer.close();
    }
    else if (m_state == State::WAITING && !m_held.empty())
    {
        m_logger.warning() << m_held.size() << " blocks of samples of the start " << m_start
                           << " of node " << m_drone
                           << " dropped: its description never came whole";
    }
    m_held.clear();
    m_state = State::CLOSED;
}

std::uint32_t StartStream::blocksDropped() const
{
    return m_dropped;
}

} // namespace quadrille::telemetry
