#pragma once

#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/services/reliable_sender.hpp"
#include "datalink/types/node_id.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/linux/ground_config.hpp"

#include <cstdint>
#include <mutex>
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
     *                drone at once (see ReliableSenderBuffers); must outlive the store
     */
    TelemetryConfigStore(datalink::DatalinkManager &datalink,
                         diag::DiagManager &diag,
                         datalink::ReliableSenderStorage storage);

    ~TelemetryConfigStore() = default;

    TelemetryConfigStore(const TelemetryConfigStore &) = delete;
    TelemetryConfigStore(TelemetryConfigStore &&) = delete;
    TelemetryConfigStore &operator=(const TelemetryConfigStore &) = delete;
    TelemetryConfigStore &operator=(TelemetryConfigStore &&) = delete;

  public:
    /**
     * @brief Set the configuration
     * @note From any thread but the thread of datalink. A refused configuration is logged and
     *       changes nothing: the number does not move and nothing is sent. Kept, it takes the
     *       next number, from 1, and goes to every flight controller that appeared.
     * @param config The configuration
     * @return OK, or why it is refused
     */
    [[nodiscard]] SetResult set(GroundConfig config);

    /**
     * @brief Get the configuration kept
     * @return It; empty until the first set()
     */
    [[nodiscard]] GroundConfig current() const;

  private:
    /** @brief Send the current configuration to a drone that appeared, in the thread of
     *         datalink */
    void onDroneAppeared(datalink::NodeId node);

    /** @brief A drone lost: nothing, it keeps what it was sent and gets the current one when it
     *         appears again */
    void onDroneLost(datalink::NodeId node);

    /** @brief Send the parts of the current configuration to a drone; the lock held. A drone
     *         the datalink has forgotten is dropped from the drones known. */
    void sendTo(datalink::NodeId node);

  private:
    diag::Logger m_logger;
    datalink::ReliableSender<telemetry_Config> m_sender;
    mutable std::mutex m_mutex;             ///< Guards what follows
    GroundConfig m_config;                  ///< The configuration kept
    std::uint32_t m_number{0};              ///< Its number; 0 before the first set()
    std::vector<datalink::NodeId> m_drones; ///< The drones that appeared, and are not forgotten
    datalink::NodeWatch m_watch;            ///< Last: it calls the methods above
};

} // namespace quadrille::telemetry
