#pragma once

#include "sim/services/gazebo_clock_driver.hpp"
#include "time/services/abs_clock_driver.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <mutex>
#include <optional>
#include <string>

namespace quadrille::sim
{

/**
 * @brief What exists on the simulation platform only (docs/architecture/logical-components.md):
 *        today, the time played by Gazebo
 * @note Reads the clock of Gazebo with gz-transport, and moves the logical timers to it: the
 *       calls of a timer run in the thread of gz-transport, one time of Gazebo at a time. It
 *       gives the same time to the time as the driver of the logical clock, until the old time is
 *       removed.
 */
class SimManager : public act::foundation::AbsManager
{
  public:
    /** @brief How long init() waits for the first time of Gazebo, by default */
    static constexpr std::chrono::milliseconds DEFAULT_FIRST_CLOCK_TIMEOUT{5'000};

  public:
    /**
     * @brief Constructor
     * @param clockTopic The topic of the clock of Gazebo
     * @param firstClockTimeout How long init() waits, in real time, for the first time of Gazebo
     */
    explicit SimManager(std::string clockTopic = "/clock",
                        std::chrono::milliseconds firstClockTimeout = DEFAULT_FIRST_CLOCK_TIMEOUT);

    /** @brief Stops reading the clock of Gazebo before its driver is destroyed */
    ~SimManager() override = default;

  public:
    /**
     * @brief Subscribe to the clock of Gazebo, and wait for its first time
     * @return true once the logical clock has the time of Gazebo, false otherwise
     */
    bool init() override;

    /**
     * @brief Get the driver of the logical clock, for the time manager
     * @return The driver, which lives as long as the manager
     */
    [[nodiscard]] time::AbsClockDriver &logicalClockDriver();

    /**
     * @brief The timers of the logical clock: the time of Gazebo
     * @return The manager, which lives as long as this one; its timers are destroyed before it
     */
    [[nodiscard]] act::timer::AbsTimerManager &logicalTimers();

    /**
     * @brief Take no more time from Gazebo; returns once a time being taken is done
     * @note The program calls it first when it stops, so no timer of the logical clock is called
     *       while the components are stopped and destroyed.
     */
    void stop();

  private:
    /** @brief Give the simulated time of a message of the clock of Gazebo to the driver */
    void onClock(const gz::msgs::Clock &clock);

  private:
    std::string m_clockTopic;
    std::chrono::milliseconds m_firstClockTimeout;
    GazeboClockDriver m_clockDriver;
    act::timer::ManualTimerManager m_logicalTimers;
    // Held while a time is taken: the passes of the manager never overlap, and stop() waits for
    // the one in progress.
    std::mutex m_mutex;
    bool m_hasTime{false};
    bool m_stopped{false};
    // Last: destroyed first, so no new message reaches the driver once it is gone; made by
    // init(), where what it throws is caught.
    std::optional<gz::transport::Node> m_node;
};

} // namespace quadrille::sim
