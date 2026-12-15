#include "telemetry/services/telemetry_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/models/telemetry_stats.hpp"
#include "telemetry/services/abs_telemetry_driver.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
#include "telemetry/services/config_assembler.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/utilities/seconds_held.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <pb.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{

namespace
{

    /** @brief Holds the lock of a driver for its scope */
    class DriverLock
    {
      public:
        explicit DriverLock(AbsTelemetryDriver &driver)
            : m_driver(driver)
        {
            m_driver.lock();
        }
        ~DriverLock()
        {
            m_driver.unlock();
        }

        DriverLock(const DriverLock &) = delete;
        DriverLock(DriverLock &&) = delete;
        DriverLock &operator=(const DriverLock &) = delete;
        DriverLock &operator=(DriverLock &&) = delete;

      private:
        AbsTelemetryDriver &m_driver;
    };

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

TelemetryManager::TelemetryManager(time::TimeManager &time,
                                   diag::DiagManager &diag,
                                   AbsTelemetryDriver &driver,
                                   AbsTelemetryUplink &uplink,
                                   std::uint32_t start,
                                   std::size_t sampleSlots)
    : m_time(time),
      m_driver(driver),
      m_uplink(uplink),
      m_logger(diag.createLogger("telemetry")),
      m_start(start),
      m_sampleSlots(sampleSlots),
      m_tree(m_logger, *this, driver),
      m_tick(time.createTimer<time::SystemClock, &TelemetryManager::onTick>(*this))
{
    m_packer.begin(m_start, 0);
}

TelemetryManager::~TelemetryManager()
{
    stop();
}

bool TelemetryManager::init()
{
    const AbsTelemetryDriver::StartResult started = m_driver.start(*this);
    if (started != AbsTelemetryDriver::StartResult::OK)
    {
        m_logger.error() << "the thread did not start: " << static_cast<unsigned>(started);
        return false;
    }
    m_started = true;
    m_tick.start(TELEMETRY_PERIOD);
    return true;
}

void TelemetryManager::stop()
{
    if (!m_started)
    {
        return;
    }
    m_started = false;
    m_tick.stop();
    m_driver.stop();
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
        const DriverLock lock{m_driver};
        result = m_assembler.take(part);
        if (result == ConfigAssembler::TakeResult::WHOLE)
        {
            m_configWhole = true;
        }
    }
    if (result == ConfigAssembler::TakeResult::WHOLE)
    {
        m_driver.wakeUp();
    }
    else if (result == ConfigAssembler::TakeResult::MALFORMED)
    {
        m_logger.warning() << "a part of a configuration is not valid, dropped: number "
                           << part.number << ", part " << part.part << " of " << part.parts;
    }
}

TelemetryStats TelemetryManager::stats() const
{
    const DriverLock lock{m_driver};
    return m_stats;
}

void TelemetryManager::onTick()
{
    m_driver.wakeUp();
}

void TelemetryManager::push(const QueuedSample &sample)
{
    SampleQueue &queue = m_queues.at(m_filling);
    if (queue.count >= SAMPLE_QUEUE)
    {
        ++m_stats.queueDropped;
        ++m_stats.samplesLost;
        ++m_pendingLost;
        return;
    }
    queue.samples.at(queue.count) = sample;
    ++queue.count;
}

void TelemetryManager::countLost(std::uint32_t samples)
{
    m_stats.samplesLost += samples;
    m_pendingLost += samples;
}

bool TelemetryManager::takeWholeConfig()
{
    const DriverLock lock{m_driver};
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

void TelemetryManager::onWakeUp()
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
        const DriverLock lock{m_driver};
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
             m_time.now<time::SystemClock>() - *m_firstSampleAt >= FLUSH_PERIOD)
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
        const DriverLock lock{m_driver};
        m_stats.config = m_config;
    }
    m_packer.begin(m_start, m_config);
    m_describeNext = 0;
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
                                 .channels = static_cast<std::uint8_t>(group->channels().size())};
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
    for (std::size_t i = 0; i < packing.count; ++i)
    {
        pack(packing.samples.at(i));
    }
    packing.count = 0;
}

void TelemetryManager::pack(const QueuedSample &sample)
{
    const bool wasEmpty = m_packer.empty();
    if (m_packer.add(sample) == SamplesPacker::AddResult::FULL)
    {
        sendRecord();
        const SamplesPacker::AddResult again = m_packer.add(sample);
        static_cast<void>(again); // an empty record always takes a sample
        m_firstSampleAt = m_time.now<time::SystemClock>();
    }
    else if (wasEmpty)
    {
        m_firstSampleAt = m_time.now<time::SystemClock>();
    }
}

void TelemetryManager::sendRecord()
{
    const std::uint32_t samples = m_packer.samples();
    const telemetry_Samples &record = m_packer.finish(m_lostCarry);
    const time::TimePoint<time::SystemClock> before = m_time.now<time::SystemClock>();
    const AbsTelemetryUplink::SendResult result = m_uplink.sendSamples(record);
    const time::Duration took = m_time.now<time::SystemClock>() - before;
    {
        const DriverLock lock{m_driver};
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
        if (describe(m_describeNext, description) &&
            m_uplink.sendDescription(description) != AbsTelemetryUplink::SendResult::OK)
        {
            break;
        }
        ++m_describeNext;
    }
}

bool TelemetryManager::describe(std::size_t index, telemetry_Description &out)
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
    out.channels_count = static_cast<pb_size_t>(channels.size());
    for (std::size_t i = 0; i < channels.size(); ++i)
    {
        telemetry_Channel &channel = out.channels[i]; // NOLINT(*-pro-bounds-constant-array-index)
        copyTextToField(channel.name, channels[i].name);
        copyTextToField(channel.unit, channels[i].unit);
        channel.scale = channels[i].scale;
    }
    return true;
}

void TelemetryManager::reportLost()
{
    if (m_lostUnreported == 0)
    {
        return;
    }
    const time::TimePoint<time::SystemClock> now = m_time.now<time::SystemClock>();
    if (m_lastLostWarning.has_value() && now - *m_lastLostWarning < LOST_WARNING_PERIOD)
    {
        return;
    }
    m_logger.warning() << m_lostUnreported << " samples lost";
    m_lostUnreported = 0;
    m_lastLostWarning = now;
}

} // namespace quadrille::telemetry
