#pragma once

#include "recording_sample_sink.hpp"

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "telemetry/utilities/counts.hpp"

#include <act_os/clock.hpp>
#include <act_os/mutex.hpp>

#include <array>
#include <cstddef>
#include <limits>
#include <string_view>
#include <vector>

namespace quadrille::telemetry
{

/** @brief A sample published, as the ground reads it */
struct PublishedSample
{
    act::os::Clock::time_point time; ///< The time of the sample, logical
    std::vector<float> values;       ///< One per channel of its group, read back from the counts
};

/**
 * @brief A telemetry for the tests: a tree of its own, whose groups are found by their path, and
 *        whose samples are kept
 * @note Allocates: on the laptop only. Made before what it is given to, and destroyed after.
 */
class RecordingTelemetry
{
  public:
    /**
     * @brief Constructor: make the tree
     * @param diag The logs, where a refused group is logged; must outlive this
     */
    explicit RecordingTelemetry(diag::DiagManager &diag)
        : m_logger(diag.createLogger("telemetry")),
          m_tree(m_logger, m_sink, m_mutex)
    {
    }

    /** @brief Nothing special */
    ~RecordingTelemetry() = default;

    RecordingTelemetry(const RecordingTelemetry &) = delete;
    RecordingTelemetry(RecordingTelemetry &&) = delete;
    RecordingTelemetry &operator=(const RecordingTelemetry &) = delete;
    RecordingTelemetry &operator=(RecordingTelemetry &&) = delete;

  public:
    /**
     * @brief Get the root of the tree
     * @return The node `root`
     */
    [[nodiscard]] TelemetryNode &root()
    {
        return m_tree.root();
    }

    /** @brief Turn every group on, at its natural rate; called once the groups are made, as a
     *         group made after is refused */
    void turnOn()
    {
        // A rate is capped at the natural rate of each group.
        const std::array<RateEntry, 1> entries{
            {{.path = "root", .hz = std::numeric_limits<std::uint16_t>::max()}}};
        static_cast<void>(m_tree.applyRates(entries));
    }

    /**
     * @brief Find a group
     * @param path The path of the group
     * @return The group; nullptr when there is none
     */
    [[nodiscard]] const TelemetryGroup *group(std::string_view path)
    {
        std::array<char, PATH_SIZE + 1> buffer{};
        for (std::size_t index = 0; index < m_tree.groupCount(); ++index)
        {
            const TelemetryGroup *group = m_tree.group(index);
            if (group != nullptr && group->node().path(buffer) == path)
            {
                return group;
            }
        }
        return nullptr;
    }

    /**
     * @brief Get the samples of a group
     * @param path The path of the group
     * @return Its samples, in order; none when there is no such group
     */
    [[nodiscard]] std::vector<PublishedSample> samplesOf(std::string_view path)
    {
        std::vector<PublishedSample> samples;
        const TelemetryGroup *found = group(path);
        if (found == nullptr)
        {
            return samples;
        }
        for (const OwnedSample &sample : m_sink.samples)
        {
            if (sample.group != found->index())
            {
                continue;
            }
            PublishedSample published{.time = sample.time, .values = {}};
            for (std::size_t channel = 0; channel < sample.counts.size(); ++channel)
            {
                const ChannelSpec &spec = found->channels()[channel];
                published.values.push_back(
                    fromCount(sample.counts[channel], spec.scale, spec.offset));
            }
            samples.push_back(published);
        }
        return samples;
    }

  private:
    diag::Logger m_logger;      ///< Of the tree
    RecordingSampleSink m_sink; ///< Keeps the samples published
    act::os::Mutex m_mutex;     ///< The lock of the tree
    TelemetryTree m_tree;       ///< Last: it uses the three above
};

} // namespace quadrille::telemetry
