#pragma once

#include "sim/services/gazebo_clock_driver.hpp"
#include "time/services/abs_clock_driver.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>

#include <string>

namespace quadrille::sim
{

/**
 * @brief What exists on the simulation platform only (docs/architecture/logical-components.md):
 *        today, the time played by Gazebo
 * @note Reads the clock of Gazebo with gz-transport, and gives it to the time as the driver of
 *       the logical clock.
 */
class SimManager : public act::foundation::AbsManager
{
  public:
    /**
     * @brief Constructor
     * @param clockTopic The topic of the clock of Gazebo
     */
    explicit SimManager(std::string clockTopic = "/clock");

    /** @brief Stops reading the clock of Gazebo before its driver is destroyed */
    ~SimManager() override = default;

  public:
    /**
     * @brief Subscribe to the clock of Gazebo
     * @return true if subscribed, false otherwise
     */
    bool init() override;

    /**
     * @brief Get the driver of the logical clock, for the time manager
     * @return The driver, which lives as long as the manager
     */
    [[nodiscard]] time::AbsClockDriver &logicalClockDriver();

  private:
    /** @brief Give the simulated time of a message of the clock of Gazebo to the driver */
    void onClock(const gz::msgs::Clock &clock);

  private:
    std::string m_clockTopic;
    GazeboClockDriver m_clockDriver;
    // Last: destroyed first, so no message reaches the driver once it is gone.
    gz::transport::Node m_node;
};

} // namespace quadrille::sim
