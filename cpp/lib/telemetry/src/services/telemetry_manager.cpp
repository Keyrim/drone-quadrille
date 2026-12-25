#include "telemetry/services/telemetry_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/models/sample_queue_buffers.hpp"
#include "telemetry/models/telemetry_stats.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/config_assembler.hpp"
#include "telemetry/services/sample_queue.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "telemetry/utilities/seconds_held.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>
#include <pb.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>
#include <span>
#include <string_view>
#include <variant>

namespace quadrille::telemetry
{

namespace
{

    /** @brief Copy a text in a field of a message, cut to the field */
    template <std::size_t N>
    void copyText(std::array<char, N> &to, std::string_view from)
    {
        const std::size_t size = std::min(from.size(), N - 1);
        std::copy_n(from.begin(), size, to.begin());
        to[size] = '\0';
    }

    /** @brief Copy a text in a C array of a message, cut to the array */
    template <std::size_t N>
    void copyTextToField(char (&to)[N], const char *from) // NOLINT(*-avoid-c-arrays)
    {
        const std::size_t size = std::min(std::strlen(from), N - 1);
        std::copy_n(from, size, to); // NOLINT(*-pointer-arithmetic)
        to[size] = '\0';             // NOLINT(*-pointer-arithmetic)
    }

} // namespace

TelemetryManager::TelemetryManager(time::Clocks clocks,
                                   diag::DiagManager &diag,
                                   act::ao::AbsActiveObject<TelemetryEvent> &events,
                                   AbsTelemetryUplink &uplink,
                                   SampleQueueStorage queues,
                                   std::uint32_t start,
                                   std::size_t sampleSlots)
    : m_clocks(clocks),
      m_events(events),
      m_uplink(uplink),
      m_logger(diag.createLogger("telemetry")),
      m_start(start),
      m_sampleSlots(sampleSlots),
      m_tree(m_logger, *this, m_mutex),
      m_queues{SampleQueue{queues.first}, SampleQueue{queues.second}},
      m_tick(clocks.system, [this](act::timer::Timer::StartId start) { postPassDue(start); })
{
    m_packer.begin(m_start, 0);
}

bool TelemetryManager::init()
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(TelemetryStart{});
    ACT_OS_ASSERT(isAccepted && "the queue of telemetry is empty before its start");
    return true;
}

void TelemetryManager::stop()
{
    m_tick.stop();
}

void TelemetryManager::handle(const TelemetryEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

TelemetryNode &TelemetryManager::root()
{
    return m_tree.root();
}

TelemetryNode TelemetryManager::createNode(const char *name)
{
    return root().createNode(name);
}

void TelemetryManager::takeConfigPart(const telemetry_Config &part)
{
    ConfigAssembler::TakeResult result{};
    {
        const std::lock_guard lock{m_mutex};
        result = m_assembler.take(part);
        if (result == ConfigAssembler::TakeResult::WHOLE)
        {
            m_configWhole = true;
        }
    }
    if (result == ConfigAssembler::TakeResult::WHOLE)
    {
        postConfigWhole();
    }
    else if (result == ConfigAssembler::TakeResult::MALFORMED)
    {
        m_logger.warning() << "a part of a configuration is not valid, dropped: number "
                           << part.number << ", part " << part.part << " of " << part.parts;
    }
}

TelemetryStats TelemetryManager::stats() const
{
    const std::lock_guard lock{m_mutex};
    return m_stats;
}

void TelemetryManager::postPassDue(act::timer::Timer::StartId start)
{
    // A wake-up: one at most waits, and the pass packs whatever came meanwhile.
    if (m_passDueWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(TelemetryPassDue{start}))
    {
        // Refused, and counted by the object: the next pass due is posted, so that telemetry does
        // not stall.
        m_passDueWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void TelemetryManager::postConfigWhole()
{
    // A wake-up: one at most waits, and its pass takes the configuration whole when it runs.
    if (m_configWholeWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(TelemetryConfigWhole{}))
    {
        // Refused, and counted by the object: the configuration stays whole, and the next pass
        // takes it.
        m_configWholeWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void TelemetryManager::take(const TelemetryStart & /*start*/)
{
    m_tick.startPeriodic(TELEMETRY_PERIOD);
}

void TelemetryManager::take(const TelemetryPassDue &passDue)
{
    // Cleared first: a pass due from now on is posted, and packs what comes after this one.
    m_passDueWaits.exchange(false, std::memory_order_acq_rel);
    // A call that a pass of the timers had taken when the timer was stopped or started again.
    if (!m_tick.isCurrent(passDue.start))
    {
        return;
    }
    pass();
}

void TelemetryManager::take(const TelemetryConfigWhole & /*whole*/)
{
    // Cleared first: a configuration whole from now on is posted, and applied by a pass of its
    // own.
    m_configWholeWaits.exchange(false, std::memory_order_acq_rel);
    pass();
}

std::span<std::int16_t> TelemetryManager::reserve(act::os::Clock::time_point time,
                                                  std::uint8_t group,
                                                  std::uint8_t channels)
{
    const std::span<std::int16_t> counts = m_queues.at(m_filling).add(time, group, channels);
    if (counts.empty())
    {
        ++m_stats.queueDropped;
        ++m_stats.samplesLost;
        ++m_pendingLost;
    }
    return counts;
}

void TelemetryManager::countLost(std::uint32_t samples)
{
    m_stats.samplesLost += samples;
    m_pendingLost += samples;
}

bool TelemetryManager::takeWholeConfig()
{
    const std::lock_guard lock{m_mutex};
    if (!m_configWhole)
    {
        return false;
    }
    m_configWhole = false;
    const std::span<const RateEntry> entries = m_assembler.entries();
    m_applying.count = entries.size();
    for (std::size_t i = 0; i < entries.size(); ++i)
    {
        copyText(m_applying.paths.at(i), entries[i].path);
        m_applying.entries.at(i) =
            RateEntry{.path = std::string_view{m_applying.paths.at(i).data(),
                                               std::min(entries[i].path.size(), PATH_SIZE)},
                      .hz = entries[i].hz};
    }
    return true;
}

void TelemetryManager::pass()
{
    const bool hasConfig = takeWholeConfig();
    if (hasConfig)
    {
        m_tree.planRates({m_applying.entries.data(), m_applying.count}, m_plan);
    }
    // The new rates and the swap of the queues are one hold of the lock: each sample queued is
    // in the queue of the configuration whose rates kept it.
    std::size_t packing = 0;
    {
        const std::lock_guard lock{m_mutex};
        if (hasConfig)
        {
            m_tree.commitRates(m_plan);
        }
        packing = m_filling;
        m_filling = 1 - m_filling;
        m_lostCarry += m_pendingLost;
        m_lostUnreported += m_pendingLost;
        m_pendingLost = 0;
    }
    packQueue(packing);
    if (hasConfig)
    {
        // A record never mixes two configurations: the rows of the old one go first
        if (!m_packer.empty())
        {
            sendRecord();
        }
        startConfig();
    }
    else if (!m_packer.empty() && m_firstSampleAt.has_value() &&
             m_clocks.system.now() - *m_firstSampleAt >= FLUSH_PERIOD)
    {
        sendRecord();
    }
    if (m_configured)
    {
        sendDescriptions();
    }
    reportLost();
}

void TelemetryManager::startConfig()
{
    // The first configuration is number 1, whatever it turns on; then one more for each that
    // changes a rate
    if (!m_configured)
    {
        m_config = 1;
    }
    else if (m_plan.outcome.changed)
    {
        ++m_config;
    }
    m_configured = true;
    {
        const std::lock_guard lock{m_mutex};
        m_stats.config = m_config;
    }
    m_packer.begin(m_start, m_config);
    m_describeNext = 0;
    m_describeFirst = 0;
    logConfig();
    for (std::size_t entry = 0; entry < m_applying.count; ++entry)
    {
        if (entry < MAX_CONFIG_ENTRIES && ((m_plan.outcome.unknown >> entry) & 1U) != 0)
        {
            m_logger.warning() << m_applying.entries.at(entry).path << " names no node, ignored";
        }
    }
}

void TelemetryManager::logConfig()
{
    std::array<GroupLoad, MAX_GROUPS> loads{};
    std::size_t on = 0;
    const std::size_t count = m_tree.groupCount();
    for (std::size_t index = 0; index < count; ++index)
    {
        const TelemetryGroup *group = m_tree.group(index);
        if (group == nullptr || group->appliedHz() == 0)
        {
            continue;
        }
        std::array<char, PATH_SIZE + 1> buffer{};
        m_logger.info() << "config " << m_config << ": " << group->node().path(buffer) << ' '
                        << group->appliedHz() << " Hz";
        loads.at(on) = GroupLoad{.hz = group->appliedHz(),
                                 .channels = static_cast<std::uint8_t>(group->channels().size()),
                                 .index = static_cast<std::uint8_t>(index)};
        ++on;
    }
    const std::optional<float> held = estimateSecondsHeld({loads.data(), on}, m_sampleSlots);
    if (held.has_value())
    {
        m_logger.info() << "config " << m_config << " holds about " << *held << " s of a cut";
    }
    else
    {
        m_logger.info() << "config " << m_config << ": no group on";
    }
}

void TelemetryManager::packQueue(std::size_t queue)
{
    SampleQueue &packing = m_queues.at(queue);
    std::size_t position = 0;
    while (const std::optional<QueuedSample> sample = packing.next(position))
    {
        pack(*sample);
    }
    packing.clear();
}

void TelemetryManager::pack(const QueuedSample &sample)
{
    const bool wasEmpty = m_packer.empty();
    if (m_packer.add(sample) == SamplesPacker::AddResult::FULL)
    {
        sendRecord();
        const SamplesPacker::AddResult again = m_packer.add(sample);
        static_cast<void>(again); // an empty record always takes a sample
        m_firstSampleAt = m_clocks.system.now();
    }
    else if (wasEmpty)
    {
        m_firstSampleAt = m_clocks.system.now();
    }
}

void TelemetryManager::sendRecord()
{
    const std::uint32_t samples = m_packer.samples();
    const telemetry_Samples &record = m_packer.finish(m_lostCarry);
    const act::os::Clock::time_point before = m_clocks.system.now();
    const AbsTelemetryUplink::SendResult result = m_uplink.sendSamples(record);
    const act::os::Clock::duration took = m_clocks.system.now() - before;
    {
        const std::lock_guard lock{m_mutex};
        m_stats.longestSend = std::max(m_stats.longestSend, took);
        if (result == AbsTelemetryUplink::SendResult::OK)
        {
            ++m_stats.recordsSent;
        }
        else
        {
            m_stats.samplesLost += samples;
        }
    }
    if (result == AbsTelemetryUplink::SendResult::OK)
    {
        m_lostCarry = 0;
    }
    else
    {
        m_lostCarry += samples;
        m_lostUnreported += samples;
    }
    m_firstSampleAt.reset();
    m_packer.begin(m_start, m_config);
}

void TelemetryManager::sendDescriptions()
{
    const std::size_t count = m_tree.groupCount();
    while (m_describeNext < count)
    {
        telemetry_Description description = telemetry_Description_init_zero;
        if (describe(m_describeNext, m_describeFirst, description))
        {
            if (m_uplink.sendDescription(description) != AbsTelemetryUplink::SendResult::OK)
            {
                break;
            }
            m_describeFirst = static_cast<std::uint8_t>(m_describeFirst + CHANNELS_PER_PART);
            if (m_describeFirst < description.channel_count)
            {
                continue;
            }
        }
        m_describeFirst = 0;
        ++m_describeNext;
    }
}

bool TelemetryManager::describe(std::size_t index, std::size_t first, telemetry_Description &out)
{
    const TelemetryGroup *group = m_tree.group(index);
    if (group == nullptr)
    {
        return false;
    }
    std::array<char, PATH_SIZE + 1> buffer{};
    const std::string_view path = group->node().path(buffer);
    out.start = m_start;
    out.config = m_config;
    out.groups = static_cast<std::uint8_t>(m_tree.groupCount());
    out.index = static_cast<std::uint8_t>(index);
    std::ranges::copy(path, static_cast<char *>(out.path));
    out.natural_hz = group->naturalHz();
    out.applied_hz = group->appliedHz();
    const std::span<const ChannelSpec> channels = group->channels();
    const std::span<const ChannelSpec> part =
        channels.subspan(first, std::min(channels.size() - first, CHANNELS_PER_PART));
    out.channel_count = static_cast<std::uint8_t>(channels.size());
    out.first_channel = static_cast<std::uint8_t>(first);
    out.channels_count = static_cast<pb_size_t>(part.size());
    for (std::size_t i = 0; i < part.size(); ++i)
    {
        telemetry_Channel &channel = out.channels[i]; // NOLINT(*-pro-bounds-constant-array-index)
        copyTextToField(channel.name, part[i].name);
        copyTextToField(channel.unit, part[i].unit);
        channel.scale = part[i].scale;
        channel.offset = part[i].offset;
    }
    return true;
}

void TelemetryManager::reportLost()
{
    if (m_lostUnreported == 0)
    {
        return;
    }
    const act::os::Clock::time_point now = m_clocks.system.now();
    if (m_lastLostWarning.has_value() && now - *m_lastLostWarning < LOST_WARNING_PERIOD)
    {
        return;
    }
    m_logger.warning() << m_lostUnreported << " samples lost";
    m_lostUnreported = 0;
    m_lastLostWarning = now;
}

} // namespace quadrille::telemetry
