#pragma once

#include <act_foundation/services/abs_manager.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>

namespace quadrille::sim
{

/**
 * @brief What exists on the simulation platform only (docs/architecture/logical-components.md):
 *        today, the time played by Gazebo
 * @note Reads the clock of Gazebo with gz-transport, and moves the logical timers to it: the
 *       calls of a timer run in the thread of gz-transport, one time of Gazebo at a time.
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

    /** @brief Stops reading the clock of Gazebo before the logical timers are destroyed */
    ~SimManager() override = default;

  public:
    /**
     * @brief Subscribe to the clock of Gazebo, and wait for its first time
     * @return true once the logical clock has the time of Gazebo, false otherwise
     */
    bool init() override;

    /**
     * @brief The timers of the logical clock: the time of Gazebo
     * @return The manager, which lives as long as this one; its timers are destroyed before it
     */
    [[nodiscard]] act::timer::AbsTimerManager &logicalTimers();

    /**
     * @brief Take no more time from Gazebo; returns once a time being taken is done
     * @note The program calls it first when it stops, so no timer of the logical clock is called
     *       while the components are stopped and destroyed.
     * @warning Never from a call of a timer of logicalTimers(): the mutex it takes is held while
     *          the calls of a time are made, so it would block for ever.
     */
    void stop();

  private:
    /** @brief Move the logical timers to the simulated time of a message of the clock of Gazebo:
     *         the first time sets theirs, a later one moves it on, with a call at each deadline in
     *         the way, an earlier one is ignored */
    void onClock(const gz::msgs::Clock &clock);

  private:
    std::string m_clockTopic;
    std::chrono::milliseconds m_firstClockTimeout;
    act::timer::ManualTimerManager m_logicalTimers;
    // Held while a time is taken: the passes of the manager never overlap, and stop() waits for
    // the one in progress.
    std::mutex m_mutex;
    // Told when the first time of Gazebo is taken, which init() waits for.
    std::condition_variable m_firstTime;
    bool m_hasTime{false};
    bool m_stopped{false};
    // Last: destroyed first, so no new message reaches the timers once they are gone; made by
    // init(), where what it throws is caught.
    std::optional<gz::transport::Node> m_node;
};

} // namespace quadrille::sim
