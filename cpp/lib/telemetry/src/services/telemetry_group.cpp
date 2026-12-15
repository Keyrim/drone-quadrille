#include "telemetry/services/telemetry_group.hpp"

#include "diag/services/logger.hpp"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/services/abs_sample_sink.hpp"
#include "telemetry/services/abs_telemetry_driver.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "telemetry/utilities/counts.hpp"
#include "telemetry/utilities/telemetry_path.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{

namespace
{

    constexpr char FIRST_PRINTABLE = ' ';
    constexpr char LAST_PRINTABLE = '~';

    std::string_view viewOf(const char *text)
    {
        return text == nullptr ? std::string_view{} : std::string_view{text};
    }

    /** @brief A unit is printable ASCII without the characters that split a CSV line */
    bool isValidUnit(const char *unit)
    {
        if (unit == nullptr)
        {
            return false;
        }
        const std::string_view text{unit};
        if (text.size() > UNIT_SIZE)
        {
            return false;
        }
        return std::ranges::all_of(text, [](char character) {
            return character >= FIRST_PRINTABLE && character <= LAST_PRINTABLE &&
                   character != ',' && character != '"';
        });
    }

    /** @brief Why a channel is refused; nullptr when it holds */
    const char *channelFault(const ChannelSpec &channel)
    {
        const std::string_view name = viewOf(channel.name);
        if (!isValidName(name) || name.size() > NAME_SIZE)
        {
            return "its name is not valid";
        }
        if (!isValidUnit(channel.unit))
        {
            return "its unit is not valid";
        }
        if (!std::isfinite(channel.scale) || channel.scale <= 0.0F)
        {
            return "its scale is not finite and positive";
        }
        return nullptr;
    }

} // namespace

TelemetryGroup::TelemetryGroup(TelemetryNode &parent,
                               const char *name,
                               std::uint16_t naturalHz,
                               std::span<const ChannelSpec> channels)
    : m_node(parent.m_tree, &parent, name),
      m_naturalHz(naturalHz),
      m_channels(channels),
      m_tree(parent.m_tree)
{
    if (!check())
    {
        return;
    }
    switch (m_tree.addGroup(*this, m_index))
    {
        case TelemetryTree::AddResult::OK:
            m_valid = true;
            break;
        case TelemetryTree::AddResult::CLOSED:
            m_tree.m_logger.error() << "telemetry: group " << viewOf(name)
                                    << " refused: the first configuration was applied";
            break;
        case TelemetryTree::AddResult::FULL:
            m_tree.m_logger.error() << "telemetry: group " << viewOf(name)
                                    << " refused: the groups are " << MAX_GROUPS << " already";
            break;
    }
}

TelemetryGroup::~TelemetryGroup()
{
    if (m_valid)
    {
        m_tree.removeGroup(m_index);
    }
}

bool TelemetryGroup::check() const
{
    const diag::Logger &logger = m_tree.m_logger;
    const std::string_view name = viewOf(m_node.name());

    if (!m_node.hasValidNames())
    {
        logger.error() << "telemetry: group " << name
                       << " refused: a name of its path is not valid";
        return false;
    }
    std::array<char, PATH_SIZE + 1> buffer{};
    if (m_node.path(buffer).empty())
    {
        logger.error() << "telemetry: group " << name << " refused: its path is too long";
        return false;
    }
    if (m_naturalHz == 0)
    {
        logger.error() << "telemetry: group " << name << " refused: its natural rate is 0";
        return false;
    }
    if (m_channels.empty() || m_channels.size() > MAX_CHANNELS)
    {
        logger.error() << "telemetry: group " << name << " refused: it has " << m_channels.size()
                       << " channels, 1 to " << MAX_CHANNELS << " are allowed";
        return false;
    }
    const auto faulty = std::ranges::find_if(m_channels, [](const ChannelSpec &channel) {
        return channelFault(channel) != nullptr;
    });
    if (faulty != m_channels.end())
    {
        logger.error() << "telemetry: group " << name << " refused: channel '"
                       << viewOf(faulty->name) << "': " << channelFault(*faulty);
        return false;
    }
    return true;
}

bool TelemetryGroup::publish(time::TimePoint<time::LogicalClock> time,
                             std::span<const float> values)
{
    if (!m_valid || m_appliedHz.load(std::memory_order_relaxed) == 0)
    {
        return false;
    }
    // The sample is decided and queued under one hold of the lock: a configuration is set under
    // the lock too, so that the sample is kept by the rates of the configuration it is queued in.
    m_tree.m_driver.lock();
    const bool kept = publishLocked(time, values);
    m_tree.m_driver.unlock();
    return kept;
}

bool TelemetryGroup::publishLocked(time::TimePoint<time::LogicalClock> time,
                                   std::span<const float> values)
{
    if (!m_gate.keep(time, m_appliedHz.load(std::memory_order_relaxed), m_naturalHz))
    {
        return false;
    }
    if (values.size() != m_channels.size())
    {
        m_tree.m_sink.countLost(1);
        return true;
    }

    QueuedSample sample;
    sample.time = time;
    sample.group = m_index;
    sample.channels = static_cast<std::uint8_t>(m_channels.size());
    for (std::size_t channel = 0; channel < m_channels.size(); ++channel)
    {
        sample.counts[channel] = toCount(values[channel], m_channels[channel].scale);
    }
    m_tree.m_sink.push(sample);
    return true;
}

bool TelemetryGroup::publish(time::TimePoint<time::LogicalClock> time,
                             std::initializer_list<float> values)
{
    return publish(time, std::span<const float>{values.begin(), values.size()});
}

bool TelemetryGroup::isValid() const
{
    return m_valid;
}

std::uint8_t TelemetryGroup::index() const
{
    return m_index;
}

std::uint16_t TelemetryGroup::naturalHz() const
{
    return m_naturalHz;
}

std::uint16_t TelemetryGroup::appliedHz() const
{
    return m_appliedHz.load(std::memory_order_relaxed);
}

std::span<const ChannelSpec> TelemetryGroup::channels() const
{
    return m_channels;
}

const TelemetryNode &TelemetryGroup::node() const
{
    return m_node;
}

void TelemetryGroup::setAppliedHz(std::uint16_t hz)
{
    m_appliedHz.store(hz, std::memory_order_relaxed);
}

} // namespace quadrille::telemetry
