#pragma once

#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/queued_sample.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/models/sample_queue_buffers.hpp"
#include "telemetry/models/telemetry_stats.hpp"
#include "telemetry/services/abs_sample_sink.hpp"
#include "telemetry/services/config_assembler.hpp"
#include "telemetry/services/sample_queue.hpp"
#include "telemetry/services/samples_packer.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_os/mutex.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <variant>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

class AbsTelemetryUplink;

/**
 * @brief Telemetry of a drone: the tree where the components make their groups, the queue of the
 *        samples they keep, and the passes that pack them in records and send them through the
 *        uplink; it applies the configurations the ground sends, and describes the groups
 *
 * The handler of an active object it is given: the passes run in the thread of the object, which
 * does all the work of sending, and nothing else calls the uplink. A periodic timer of the system
 * clock posts a pass every TELEMETRY_PERIOD; a configuration whole posts one at once. The lock of
 * telemetry guards the queue, the configuration being received, the counts and the count of the
 * groups; a pass holds it only to move them and to commit the rates to the tree (commitRates,
 * with the swap of the queues), never around a call of the uplink, of the walk of the tree that
 * plans the rates, or of the logger. A publication, and the datalink thread that takes a part of
 * a configuration, wait for it too.
 */
class TelemetryManager : public act::foundation::AbsManager,
                         public act::ao::AbsActiveObjectHandler<TelemetryEvent>,
                         private AbsSampleSink
{
  public:
    /** @brief The events the object of telemetry holds: twice the kinds, as the other objects of
     *         the drone. The pass due and the configuration whole are wake-ups, each kept at one
     *         by a flag, and the start comes once; a program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<TelemetryEvent>;

    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<TelemetryEvent> + 1);

    // The group to describe, and the channel after its last part, fit a byte each.
    static_assert(MAX_GROUPS <= std::numeric_limits<std::uint8_t>::max() &&
                  MAX_CHANNELS + CHANNELS_PER_PART <= std::numeric_limits<std::uint8_t>::max());

  public:
    /**
     * @brief Constructor; nothing runs until init()
     * @param clocks The timer managers: the system clock times the passes, the flush of a record,
     *        the warnings of the samples lost and the longest send; each must outlive the manager
     * @param diag The logs, which gives the logger `telemetry`; must outlive the manager
     * @param events The active object whose handler is the manager, of QUEUE_CAPACITY, started by
     *        the program once init() succeeded; must outlive the manager
     * @param uplink Where the records go; must outlive the manager
     * @param queues The memory of the two queues of samples, of a SampleQueueBuffers; must outlive
     *        the manager
     * @param start The number of this start of the drone
     * @param sampleSlots The records the drone holds for a cut of the link, for the estimate of
     *                    the time they hold
     */
    TelemetryManager(time::Clocks clocks,
                     diag::DiagManager &diag,
                     act::ao::AbsActiveObject<TelemetryEvent> &events,
                     AbsTelemetryUplink &uplink,
                     SampleQueueStorage queues,
                     std::uint32_t start,
                     std::size_t sampleSlots);

    /** @brief Nothing special: the timer, the last member, waits for its call in progress */
    ~TelemetryManager() override = default;

    TelemetryManager(const TelemetryManager &) = delete;
    TelemetryManager(TelemetryManager &&) = delete;
    TelemetryManager &operator=(const TelemetryManager &) = delete;
    TelemetryManager &operator=(TelemetryManager &&) = delete;

  public:
    /**
     * @brief Post the start; the periodic timer of the passes then starts in the thread of the
     *        object
     * @note Called once, before the object starts.
     * @return true; nothing fails here
     */
    bool init() override;

    /**
     * @brief Stop the timer of the passes
     * @note The program then stops the object, which handles what it accepted before it ends: a
     *       pass due of the timer stopped is dropped, and a configuration whole runs its pass; one
     *       taken after is refused by the object stopped. Never called from the thread of the
     *       object.
     */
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

    /**
     * @brief Handle an event, in the thread of the object, in the order they came
     * @note A pass due of a timer stopped or started again since is dropped.
     * @param event The event
     */
    void handle(const TelemetryEvent &event) override;

    /**
     * @brief Nothing: the start event, posted before the object starts, starts the timer
     * @note Defined here, through the one of the base, so that each file that includes this
     *       header instantiates the base's: a virtual function of a template left uninstantiated
     *       differs between compilers (portability-template-virtual-member-function), as in
     *       datalink.
     */
    void onStart() override
    {
        act::ao::AbsActiveObjectHandler<TelemetryEvent>::onStart();
    }

  private:
    /** @brief The configuration being applied, copied out of the assembler */
    struct Applying
    {
        std::array<std::array<char, PATH_SIZE + 1>, MAX_CONFIG_ENTRIES> paths{};
        std::array<RateEntry, MAX_CONFIG_ENTRIES> entries{};
        std::size_t count{};
    };

    /**
     * @brief From the call of the timer: post the pass due unless one waits
     * @note A wake-up: a refusal is counted by the object, and clears the flag, so that the next
     *       pass due is posted.
     * @param start The number of the start of the call
     */
    void postPassDue(act::timer::Timer::StartId start);

    /**
     * @brief From takeConfigPart(), with the lock released: post the configuration whole unless
     *        one waits
     * @note A wake-up: refused, it clears the flag, and the next pass takes the configuration.
     */
    void postConfigWhole();

    /** @brief Start the periodic timer of the passes @param start The start, posted by init() */
    void take(const TelemetryStart &start);

    /**
     * @brief Run a pass, unless the timer was stopped or started again since
     * @param passDue The call of the timer, with the number of its start
     */
    void take(const TelemetryPassDue &passDue);

    /** @brief Run a pass, which applies the configuration @param whole The wake-up */
    void take(const TelemetryConfigWhole &whole);

    /** @brief The pass: apply a configuration whole, pack the samples, send what is due */
    void pass();

    /** @brief Give the place of a sample in the queue being filled, or count it lost when it does
     *         not fit */
    std::span<std::int16_t> reserve(act::os::Clock::time_point time,
                                    std::uint8_t group,
                                    std::uint8_t channels) override;

    /** @brief Count samples lost before a place was asked for them */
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

    /** @brief Send the parts of the descriptions not sent yet, until the uplink refuses one */
    void sendDescriptions();

    /**
     * @brief Make a part of the description of a group
     * @param index The group
     * @param first The index in the group of the first channel of the part, at most its count
     * @param out The part, zeroed by the caller
     * @return False when the group does not exist
     */
    [[nodiscard]] bool describe(std::size_t index, std::size_t first, telemetry_Description &out);

    /** @brief Warn of the samples lost, at most once per LOST_WARNING_PERIOD */
    void reportLost();

  private:
    time::Clocks m_clocks;
    act::ao::AbsActiveObject<TelemetryEvent> &m_events;
    AbsTelemetryUplink &m_uplink;
    diag::Logger m_logger;
    std::uint32_t m_start;
    std::size_t m_sampleSlots;
    /** @brief The lock of telemetry: guards what the comments below say, and the count of the
     *         groups of the tree; before the tree, which is given it */
    mutable act::os::Mutex m_mutex;
    TelemetryTree m_tree;

    /** @brief Whether a pass due waits in the queue: set by the call of the timer, cleared when it
     *         is handled or refused */
    std::atomic<bool> m_passDueWaits{false};
    /** @brief Whether a configuration whole waits in the queue: set by takeConfigPart(), cleared
     *         when it is handled or refused */
    std::atomic<bool> m_configWholeWaits{false};

    // Guarded by the lock of telemetry
    std::array<SampleQueue, 2> m_queues; ///< One fills while the thread packs the other
    std::size_t m_filling{0};            ///< The queue the groups fill
    std::uint32_t m_pendingLost{0};
    ConfigAssembler m_assembler;
    bool m_configWhole{false};
    TelemetryStats m_stats;

    // Of the thread of the object only
    Applying m_applying;
    TelemetryTree::RatePlan m_plan;
    SamplesPacker m_packer;
    std::optional<act::os::Clock::time_point> m_firstSampleAt; ///< On the system clock
    std::uint32_t m_lostCarry{0};
    std::uint32_t m_lostUnreported{0};
    std::optional<act::os::Clock::time_point> m_lastLostWarning; ///< On the system clock
    std::uint8_t m_describeNext{0};                              ///< The next group to describe
    std::uint8_t m_describeFirst{0}; ///< The first channel of its next part
    bool m_configured{false};
    std::uint32_t m_config{0};

    // The timer last: destroyed first, waiting for its call in progress, before what the call
    // uses.
    act::timer::Timer m_tick; ///< TELEMETRY_PERIOD, on the system clock
};

} // namespace quadrille::telemetry
