#pragma once

#include "time/stm32f405/abs_compare_listener.hpp"
#include "time/stm32f405/tim5_counter.hpp"

#include <act_os/clock.hpp>
#include <act_os/notification.hpp>
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>

namespace quadrille::time
{

/**
 * @brief The timer manager of the flight controller board: the time of TIM5, to the microsecond,
 *        and one of its channels that wakes the thread of the passes at the next deadline only
 * @note Its time is read from a task or from an interrupt. Its thread makes the calls: give it the
 *       highest priority, as the calls only post to their owners. Static, made at start-up, never
 *       destroyed.
 */
class Tim5TimerManager final : public act::timer::AbsTimerManager, private AbsCompareListener
{
  public:
    /**
     * @brief Constructor; the thread of the passes does not run yet
     * @param counter The counter of the time; must outlive the manager
     * @param channel The channel of the counter for the deadlines, used by nothing else
     */
    Tim5TimerManager(Tim5Counter &counter, Tim5Counter::Channel channel);

    /** @brief Never destroyed: lives as long as the program */
    ~Tim5TimerManager() = default;

    Tim5TimerManager(const Tim5TimerManager &) = delete;
    Tim5TimerManager(Tim5TimerManager &&) = delete;
    Tim5TimerManager &operator=(const Tim5TimerManager &) = delete;
    Tim5TimerManager &operator=(Tim5TimerManager &&) = delete;

  public:
    /**
     * @brief Start the counter, give it the channel, start the thread of the passes
     * @note Once, at start-up, before the scheduler of FreeRTOS starts. The timers started before
     *       are called once the scheduler runs.
     * @param config The name, the priority and the stack of the thread, which calls the timers
     */
    void start(const act::os::ThreadConfig &config);

  private:
    /** @brief The time of the counter; callable from an interrupt */
    [[nodiscard]] act::os::Clock::time_point readClock() const override;

    /** @brief Wake the thread: a start made its timer the first one, whose deadline it arms */
    void wake() override;

    /** @brief Tell if the caller is the thread of the passes, which makes the calls of the timers
     */
    [[nodiscard]] bool isPassThread() const override;

    /** @brief Wake the thread, in the interrupt of the counter: the channel matched */
    void onCompare() override;

    /** @brief The loop of the thread: a pass at each wake-up, then the channel armed */
    [[noreturn]] void run();

  private:
    Tim5Counter &m_counter;
    const Tim5Counter::Channel m_channel;
    act::os::Notification m_notification;
    act::os::Thread m_thread;
};

} // namespace quadrille::time
