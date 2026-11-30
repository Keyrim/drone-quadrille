#pragma once

#include "time/services/scheduled_call.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::time
{

class TimeManager;

/**
 * @brief A periodic call of a method of its owner, at a fixed rate
 * @note Made by TimeManager::createTimer(), on one clock. Each deadline is the previous one
 *       plus the period, so the calls do not drift; a deadline already past when the call comes
 *       is skipped, and counted in missedPeriods().
 * @note Started and stopped from any thread, never from an interrupt. The method is called in
 *       the context of the time manager: it must be short and only post to its owner.
 * @note Not destroyed while its method may be running.
 */
class Timer : private detail::ScheduledCall
{
  public:
    /**
     * @brief Start the periodic call, again from now if it is running
     * @param period Between two calls; the first one is one period from now. Zero or less is no
     *               period: the call is stopped.
     */
    void start(Duration period)
    {
        if (period <= Duration::zero())
        {
            disarm();
            return;
        }
        arm(period, period);
    }

    /** @brief Stop the periodic call; nothing if it is not running */
    void stop()
    {
        disarm();
    }

    /**
     * @brief Test if the periodic call is running
     * @return True from start() to stop()
     */
    [[nodiscard]] bool isRunning() const
    {
        return isArmed();
    }

    /**
     * @brief Get the number of calls skipped since the last start
     * @return The number of deadlines skipped because the call came too late
     */
    [[nodiscard]] std::uint32_t missedPeriods() const
    {
        return ScheduledCall::missedPeriods();
    }

  private:
    friend class quadrille::time::TimeManager;

    /**
     * @brief Constructor
     * @param service The clock service of the periodic call
     * @param callback What is called at each period
     */
    Timer(ClockService &service, detail::Callback callback)
        : ScheduledCall(service, callback)
    {
    }
};

} // namespace quadrille::time
