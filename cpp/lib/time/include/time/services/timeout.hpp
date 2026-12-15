#pragma once

#include "time/services/scheduled_call.hpp"
#include "time/types/clocks.hpp"

#include <atomic>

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

/**
 * @brief Take the event of a countdown
 * @note A countdown stopped or started again may still make the call it had begun
 *       (docs/architecture/components/time.md#risks): an event posted while the countdown
 *       runs again is from a start before, and is ignored.
 * @param due The event, cleared
 * @param countdown Its countdown
 * @return Whether the event was posted, and by the countdown that ran last
 */
[[nodiscard]] inline bool takeCountdown(std::atomic<bool> &due, const Timeout &countdown)
{
    return due.exchange(false, std::memory_order_acquire) && !countdown.isRunning();
}

} // namespace quadrille::time
