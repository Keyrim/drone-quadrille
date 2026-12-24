#pragma once

#include "flight_record.hpp"

#include <act_timer/abs_timer_manager.hpp>

#include <gz/msgs/actuators.pb.h>

#include <mutex>
#include <vector>

namespace quadrille
{

/**
 * @brief The commands of the four motors, as sim sends them to Gazebo: the speeds asked of the
 *        rotors, on the topic of simMotorsOf(). Nothing else in the check knows where they are read
 * @note Their message has no time: each has that of the logical clock as it comes, a step late at
 *       most.
 */
class CommandWatch
{
  public:
    /**
     * @brief Constructor
     * @param logicalTimers The timers of the logical clock, whose time is read; they must live
     * until stop() returned
     */
    explicit CommandWatch(const act::timer::AbsTimerManager &logicalTimers);

    /** @brief Take the speeds asked, from the thread of gz-transport */
    void onSpeeds(const gz::msgs::Actuators &speeds);

    /** @brief Take nothing more: gz-transport may still hand it a message once unsubscribed, and
     * the logical clock may be gone */
    void stop();

    /** @return The commands heard so far */
    [[nodiscard]] std::vector<flight::Timed<flight::MotorSpeeds>> commands() const;

  private:
    const act::timer::AbsTimerManager &m_logicalTimers;

    mutable std::mutex m_mutex; ///< Held by each access to what follows
    bool m_isStopped{false};
    std::vector<flight::Timed<flight::MotorSpeeds>> m_commands;
};

} // namespace quadrille
