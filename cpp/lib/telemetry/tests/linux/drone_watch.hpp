#pragma once

#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <atomic>
#include <chrono>
#include <optional>
#include <thread>

namespace quadrille::telemetry
{

/** @brief Tells the first flight controller that appears */
class DroneWatch
{
  public:
    /**
     * @brief Constructor: watches the flight controllers
     * @param datalink The datalink, started; must outlive the watch
     */
    explicit DroneWatch(datalink::DatalinkManager &datalink)
        : m_watch(datalink.watchNodes<&DroneWatch::onAppeared, &DroneWatch::onLost>(
              *this, datalink::NodeType::FLIGHT_CONTROLLER))
    {
    }

    /** @brief Get the first flight controller that appeared @return It; none yet */
    [[nodiscard]] std::optional<datalink::NodeId> drone() const
    {
        if (!m_appeared.load())
        {
            return std::nullopt;
        }
        return m_drone.load();
    }

    /**
     * @brief Wait for a flight controller
     * @param longest The longest wait
     * @return The first that appeared; none within the time
     */
    [[nodiscard]] std::optional<datalink::NodeId> waitDrone(std::chrono::seconds longest) const
    {
        constexpr std::chrono::milliseconds POLL_PERIOD{10};
        const auto end = std::chrono::steady_clock::now() + longest;
        while (!m_appeared.load() && std::chrono::steady_clock::now() < end)
        {
            std::this_thread::sleep_for(POLL_PERIOD);
        }
        return drone();
    }

  private:
    /** @brief Keep the first flight controller, in the thread of datalink */
    void onAppeared(datalink::NodeId node)
    {
        if (!m_appeared.load())
        {
            m_drone.store(node);
            m_appeared.store(true);
        }
    }

    /** @brief Nothing: the checks see a lost drone in their rows */
    void onLost(datalink::NodeId /*node*/)
    {
    }

    std::atomic<datalink::NodeId> m_drone{0};
    std::atomic<bool> m_appeared{false};
    datalink::NodeWatch m_watch; ///< Last: it calls the methods above
};

} // namespace quadrille::telemetry
