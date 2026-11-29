#pragma once

#include "time/services/scheduled_call.hpp"
#include "time/types/clocks.hpp"

namespace quadrille::time
{

class TimeManager;

/**
 * @brief A countdown: calls a method of its owner once, when it reaches zero
 * @note Made by TimeManager::createTimeout(), on one clock. Started and stopped from any thread,
 *       never from an interrupt. The method is called in the context of the time manager: it
 *       must be short and only post to its owner.
 * @note Not destroyed while its method may be running.
 */
class Timeout : private detail::ScheduledCall
{
  public:
    /**
     * @brief Start the countdown, again from the start if it is running
     * @param delay From now to the call
     */
    void start(Duration delay)
    {
        arm(delay, Duration::zero());
    }

    /** @brief Stop the countdown; nothing if it is not running */
    void stop()
    {
        disarm();
    }

    /**
     * @brief Test if the countdown is running
     * @return True from start() to the call or to stop()
     */
    [[nodiscard]] bool isRunning() const
    {
        return isArmed();
    }

  private:
    friend class quadrille::time::TimeManager;

    /**
     * @brief Constructor
     * @param service The clock service of the countdown
     * @param callback What is called when the countdown reaches zero
     */
    Timeout(ClockService &service, detail::Callback callback)
        : ScheduledCall(service, callback)
    {
    }
};

} // namespace quadrille::time
