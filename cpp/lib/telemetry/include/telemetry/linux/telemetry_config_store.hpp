#pragma once

#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/types/node_id.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <variant>
#include <vector>

namespace quadrille::datalink
{
class DatalinkManager;
} // namespace quadrille::datalink

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

/** @brief The time between two retries of the drones that could not take the whole
 *         configuration; on the system clock of the laptop */
inline constexpr act::os::Clock::duration CONFIG_RETRY_PERIOD{std::chrono::seconds{1}};

/**
 * @brief The configuration of telemetry on the ground, behind a single entry point: checks it,
 *        keeps it, numbers it and sends it to every drone that appeared
 * @note Made at start-up, once datalink is started. Not destroyed while datalink runs: its
 *       thread calls it when a drone appears. The handler of an active object it is given: a
 *       periodic timer of the system clock posts a retry every CONFIG_RETRY_PERIOD, which the
 *       thread of the object runs.
 */
class TelemetryConfigStore final : public act::ao::AbsActiveObjectHandler<ConfigStoreEvent>
{
  public:
    /** @brief The events the object of the store holds: twice the kinds, as the objects of the
     *         drone. The retry due is a wake-up, kept at one by a flag, and the start comes once;
     *         a program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<ConfigStoreEvent>;

    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<ConfigStoreEvent> + 1);

  public:
    /** @brief What set() did */
    enum class SetResult : std::uint8_t
    {
        OK,       ///< Kept, and sent
        BAD_PATH, ///< An entry has no valid path (isValidPath()): refused
        TOO_MANY, ///< More than MAX_CONFIG_ENTRIES entries: refused
        TWICE     ///< A path is in two entries: refused
    };

    /**
     * @brief Constructor: posts the start, so that the retries start with the object
     * @param clocks The timer managers: the system clock times the retries; must outlive the
     *        store
     * @param datalink The datalink that tells the drones and sends them; must outlive the store
     * @param diag The logs, which gives the logger `telemetry`; must outlive the store
     * @param events The active object whose handler is the store, of QUEUE_CAPACITY, started by
     *        the program once the store is made; must outlive the store
     * @param storage The streams and the places of the records of the sender, one stream per
     *                drone at once (see ReliableSenderBuffers); must outlive the store. The
     *                backend gives it 16 places per drone: a configuration of
     *                MAX_CONFIG_ENTRIES entries is 7 parts.
     */
    TelemetryConfigStore(time::Clocks clocks,
                         datalink::DatalinkManager &datalink,
                         diag::DiagManager &diag,
                         act::ao::AbsActiveObject<ConfigStoreEvent> &events,
                         datalink::ReliableSenderStorage storage);

    /** @brief Nothing special: the timer waits for its call in progress */
    ~TelemetryConfigStore() = default;

    TelemetryConfigStore(const TelemetryConfigStore &) = delete;
    TelemetryConfigStore(TelemetryConfigStore &&) = delete;
    TelemetryConfigStore &operator=(const TelemetryConfigStore &) = delete;
    TelemetryConfigStore &operator=(TelemetryConfigStore &&) = delete;

  public:
    /**
     * @brief Stop the timer of the retries
     * @note The program then stops the object: a retry already posted is dropped, the timer
     *       being stopped, and nothing is retried after; set() and the drones that appear still
     *       send. Nothing when stopped already. Never called from the thread of the object.
     */
    void stop();

    /**
     * @brief Set the configuration
     * @note From any thread but the thread of datalink. A refused configuration is logged and
     *       changes nothing: the number does not move and nothing is sent. Kept, it takes the
     *       next number, from 1, and goes to every flight controller that appeared and is not
     *       lost. A drone that has no place for it is retried by retryPending().
     * @param config The configuration
     * @return OK, or why it is refused
     */
    [[nodiscard]] SetResult set(GroundConfig config);

    /**
     * @brief Send again to the drones that had no place for the whole configuration, the parts
     *        they have not taken
     * @note Called by the thread of the object every CONFIG_RETRY_PERIOD, from any thread.
     */
    void retryPending();

    /**
     * @brief Get the configuration kept
     * @return It; empty until the first set()
     */
    [[nodiscard]] GroundConfig current() const;

    /**
     * @brief Handle an event, in the thread of the object
     * @note A retry due of a timer stopped since is dropped.
     * @param event The event
     */
    void handle(const ConfigStoreEvent &event) override;

    /**
     * @brief Nothing: the start event, posted before the object starts, starts the timer
     * @note Defined here, through the one of the base, so that each file that includes this
     *       header instantiates the base's: a virtual function of a template left uninstantiated
     *       differs between compilers (portability-template-virtual-member-function), as in
     *       datalink.
     */
    void onStart() override
    {
        act::ao::AbsActiveObjectHandler<ConfigStoreEvent>::onStart();
    }

  private:
    /** @brief Send the current configuration to a drone that appeared, in the thread of
     *         datalink */
    void onDroneAppeared(datalink::NodeId node);

    /** @brief Mark a drone lost, in the thread of datalink: it is sent nothing until it
     *         appears again */
    void onDroneLost(datalink::NodeId node);

    /**
     * @brief From the call of the timer: post the retry due unless one waits
     * @note A wake-up: a refusal is counted by the object, and clears the flag, so that the next
     *       retry due is posted.
     * @param start The number of the start of the call
     */
    void postRetryDue(act::timer::Timer::StartId start);

    /** @brief Start the periodic timer of the retries @param start The start, posted by the
     *         constructor */
    void take(const ConfigStoreStart &start);

    /**
     * @brief Retry the drones pending, unless the timer was stopped or started again since
     * @param retryDue The call of the timer, with the number of its start
     */
    void take(const ConfigRetryDue &retryDue);

    /** @brief A drone that appeared */
    struct Drone
    {
        datalink::NodeId id{};   ///< Its identity
        bool lost{false};        ///< Lost: sent nothing
        bool pending{false};     ///< A part was refused for want of a place
        std::size_t nextPart{0}; ///< The first part of the current configuration not taken
    };

    /**
     * @brief Send the current configuration to a drone; the lock held
     * @param node The drone
     * @param resume True to go on with the parts the drone has not taken, False to send all
     */
    void sendTo(datalink::NodeId node, bool resume);

  private:
    diag::Logger m_logger;
    act::ao::AbsActiveObject<ConfigStoreEvent> &m_events;
    datalink::ReliableSender<telemetry_Config> m_sender;
    mutable std::mutex m_mutex;  ///< Guards what follows
    GroundConfig m_config;       ///< The configuration kept
    std::uint32_t m_number{0};   ///< Its number; 0 before the first set()
    std::vector<Drone> m_drones; ///< The drones that appeared, and are not forgotten
    /** @brief Whether a retry due waits in the queue: set by the call of the timer, cleared when
     *         it is handled or refused */
    std::atomic<bool> m_retryDueWaits{false};
    // The timer and the watch last: destroyed first, each waiting for its call in progress, before
    // what the calls use.
    act::timer::Timer m_retry;   ///< CONFIG_RETRY_PERIOD, on the system clock
    datalink::NodeWatch m_watch; ///< Last: it calls the methods above
};

} // namespace quadrille::telemetry
