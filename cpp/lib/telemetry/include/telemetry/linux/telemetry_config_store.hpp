#pragma once

#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/types/node_id.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/ground_config.hpp"

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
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
 *         configuration; real time of the laptop */
inline constexpr std::chrono::seconds CONFIG_RETRY_PERIOD{1};

/**
 * @brief The configuration of telemetry on the ground, behind a single entry point: checks it,
 *        keeps it, numbers it and sends it to every drone that appeared
 * @note Made at start-up, once datalink is started. Not destroyed while datalink runs: its
 *       thread calls it when a drone appears.
 */
class TelemetryConfigStore
{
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
     * @brief Constructor
     * @param datalink The datalink that tells the drones and sends them; must outlive the store
     * @param diag The logs, which gives the logger `telemetry`; must outlive the store
     * @param storage The streams and the places of the records of the sender, one stream per
     *                drone at once (see ReliableSenderBuffers); must outlive the store. The
     *                backend gives it 16 places per drone: a configuration of
     *                MAX_CONFIG_ENTRIES entries is 7 parts.
     */
    TelemetryConfigStore(datalink::DatalinkManager &datalink,
                         diag::DiagManager &diag,
                         datalink::ReliableSenderStorage storage);

    /** @brief Stop the thread that retries, as stop() does */
    ~TelemetryConfigStore();

    TelemetryConfigStore(const TelemetryConfigStore &) = delete;
    TelemetryConfigStore(TelemetryConfigStore &&) = delete;
    TelemetryConfigStore &operator=(const TelemetryConfigStore &) = delete;
    TelemetryConfigStore &operator=(TelemetryConfigStore &&) = delete;

  public:
    /**
     * @brief Stop the thread that retries, once the retry in progress ends, and join it
     * @note Nothing is retried after; set() and the drones that appear still send. Nothing when
     *       stopped already.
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
     * @note Called by the thread of the store every CONFIG_RETRY_PERIOD, from any thread.
     */
    void retryPending();

    /**
     * @brief Get the configuration kept
     * @return It; empty until the first set()
     */
    [[nodiscard]] GroundConfig current() const;

  private:
    /** @brief Send the current configuration to a drone that appeared, in the thread of
     *         datalink */
    void onDroneAppeared(datalink::NodeId node);

    /** @brief Mark a drone lost, in the thread of datalink: it is sent nothing until it
     *         appears again */
    void onDroneLost(datalink::NodeId node);

    /** @brief The loop of the thread: retries the drones pending, every CONFIG_RETRY_PERIOD */
    void run();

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
    datalink::ReliableSender<telemetry_Config> m_sender;
    mutable std::mutex m_mutex;       ///< Guards what follows
    GroundConfig m_config;            ///< The configuration kept
    std::uint32_t m_number{0};        ///< Its number; 0 before the first set()
    std::vector<Drone> m_drones;      ///< The drones that appeared, and are not forgotten
    std::condition_variable m_wakeUp; ///< Wakes the thread to stop
    bool m_stopping{false};           ///< Guarded by m_mutex
    std::thread m_thread;             ///< Retries the drones pending
    datalink::NodeWatch m_watch;      ///< Last: it calls the methods above
};

} // namespace quadrille::telemetry
