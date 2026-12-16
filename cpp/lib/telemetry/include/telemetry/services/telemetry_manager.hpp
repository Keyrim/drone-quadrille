#pragma once

#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/models/telemetry_stats.hpp"
#include "telemetry/services/abs_sample_sink.hpp"
#include "telemetry/services/abs_telemetry_driver_listener.hpp"
#include "telemetry/services/config_assembler.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

class AbsTelemetryDriver;
class AbsTelemetryUplink;

/**
 * @brief Telemetry of a drone: the tree where the components make their groups, the queue of the
 *        samples they keep, and the thread that packs them in records and sends them through the
 *        uplink; it applies the configurations the ground sends, and describes the groups
 *
 * The thread of the driver does all the work of sending, and nothing else calls the uplink. A
 * Timer of the system clock wakes it every TELEMETRY_PERIOD; a configuration whole wakes it at
 * once. The lock of the driver guards the queue, the configuration being received, the counts
 * and the count of the groups; the thread holds it only to move them and to commit the rates to
 * the tree (commitRates, with the swap of the queues), never around a call of the uplink, of the
 * walk of the tree that plans the rates, or of the logger. A publication, and the datalink
 * thread that takes a part of a configuration, wait for it too.
 */
class TelemetryManager : public act::foundation::AbsManager,
                         private AbsTelemetryDriverListener,
                         private AbsSampleSink
{
  public:
    /**
     * @brief Constructor; nothing runs until init()
     * @param time The time, whose system clock times telemetry; must outlive the manager
     * @param diag The logs, which gives the logger `telemetry`; must outlive the manager
     * @param driver The thread and the lock of the node; must outlive the manager
     * @param uplink Where the records go; must outlive the manager
     * @param start The number of this start of the drone
     * @param sampleSlots The records the drone holds for a cut of the link, for the estimate of
     *                    the time they hold
     */
    TelemetryManager(time::TimeManager &time,
                     diag::DiagManager &diag,
                     AbsTelemetryDriver &driver,
                     AbsTelemetryUplink &uplink,
                     std::uint32_t start,
                     std::size_t sampleSlots);

    /** @brief Stop, so that nothing calls the manager once it is gone */
    ~TelemetryManager() override;

    TelemetryManager(const TelemetryManager &) = delete;
    TelemetryManager(TelemetryManager &&) = delete;
    TelemetryManager &operator=(const TelemetryManager &) = delete;
    TelemetryManager &operator=(TelemetryManager &&) = delete;

  public:
    /**
     * @brief Start the thread, then the timer
     * @return true if the thread runs, false otherwise, the reason logged
     */
    bool init() override;

    /** @brief Stop the timer, then the thread; nothing when not started */
    void stop();

    /**
     * @brief Get the root of the tree
     * @return The node `root`
     */
    [[nodiscard]] TelemetryNode &root();

    /**
     * @brief Make a node under the root
     * @param name The name of the node, a string literal
     * @return The node
     */
    [[nodiscard]] TelemetryNode createNode(const char *name);

    /**
     * @brief Take a part of a configuration, which is applied once whole
     * @param part The part
     * @note From any thread, never from an interrupt. A part that is not valid is logged and
     *       dropped.
     */
    void takeConfigPart(const telemetry_Config &part);

    /**
     * @brief Get what telemetry counts
     * @return The counts, from any thread
     */
    [[nodiscard]] TelemetryStats stats() const;

  private:
    /** @brief The configuration being applied, copied out of the assembler */
    struct Applying
    {
        std::array<std::array<char, PATH_SIZE + 1>, MAX_CONFIG_ENTRIES> paths{};
        std::array<RateEntry, MAX_CONFIG_ENTRIES> entries{};
        std::size_t count{};
    };

    /** @brief A queue of samples; the thread empties it after packing it */
    struct SampleQueue
    {
        std::array<QueuedSample, SAMPLE_QUEUE> samples{};
        std::size_t count{};
    };

    /** @brief Called by the timer, in the context of the clock: only wakes the thread */
    void onTick();

    /** @brief The pass of the thread */
    void onWakeUp() override;

    /** @brief Keep a sample in the queue being filled, or count it lost when it is full */
    void push(const QueuedSample &sample) override;

    /** @brief Count samples lost before they were pushed */
    void countLost(std::uint32_t samples) override;

    /** @brief Take a whole configuration out of the assembler, if there is one @return Whether */
    [[nodiscard]] bool takeWholeConfig();

    /** @brief Number the configuration just set, and describe the groups again */
    void startConfig();

    /** @brief Log the groups on, and the time of a cut they hold */
    void logConfig();

    /** @brief Pack the samples of a queue, then empty it */
    void packQueue(std::size_t queue);

    /** @brief Pack a sample, sending the record when it is full */
    void pack(const QueuedSample &sample);

    /** @brief Send the record being made, and begin another */
    void sendRecord();

    /** @brief Send the descriptions not sent yet, until the uplink refuses one */
    void sendDescriptions();

    /** @brief Make the description of a group @return False when the group does not exist */
    [[nodiscard]] bool describe(std::size_t index, telemetry_Description &out);

    /** @brief Warn of the samples lost, at most once per LOST_WARNING_PERIOD */
    void reportLost();

  private:
    time::TimeManager &m_time;
    AbsTelemetryDriver &m_driver;
    AbsTelemetryUplink &m_uplink;
    diag::Logger m_logger;
    std::uint32_t m_start;
    std::size_t m_sampleSlots;
    TelemetryTree m_tree;
    time::Timer m_tick;
    bool m_started{false};

    // Guarded by the lock of the driver
    std::array<SampleQueue, 2> m_queues{}; ///< One fills while the thread packs the other
    std::size_t m_filling{0};              ///< The queue the groups push to
    std::uint32_t m_pendingLost{0};
    ConfigAssembler m_assembler;
    bool m_configWhole{false};
    TelemetryStats m_stats;

    // Of the thread only
    Applying m_applying;
    TelemetryTree::RatePlan m_plan;
    SamplesPacker m_packer;
    std::optional<time::TimePoint<time::SystemClock>> m_firstSampleAt;
    std::uint32_t m_lostCarry{0};
    std::uint32_t m_lostUnreported{0};
    std::optional<time::TimePoint<time::SystemClock>> m_lastLostWarning;
    std::size_t m_describeNext{0};
    bool m_configured{false};
    std::uint32_t m_config{0};
};

} // namespace quadrille::telemetry
