#pragma once

#include "time/services/abs_clock_driver.hpp"
#include "time/stm32f405/abs_compare_listener.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>

#include <array>
#include <cstddef>
#include <optional>

namespace quadrille::time
{

/**
 * @brief A clock driver on the flight controller board: the time of TIM5, one of its channels for
 *        the deadlines, and a FreeRTOS task that makes the calls
 * @note Its task has the highest priority: the calls it makes only post to their owners.
 */
class FreeRtosClockDriver : public AbsClockDriver, public AbsCompareListener
{
  public:
    /** @brief The depth of the stack of the task, in words */
    static constexpr std::size_t STACK_DEPTH = 256;

  public:
    /**
     * @brief Constructor
     * @param counter The counter of the time; must outlive the driver
     * @param channel The channel of the counter for the deadlines of this clock
     */
    FreeRtosClockDriver(Tim5Counter &counter, Tim5Counter::Channel channel);

    /** @brief Never destroyed: lives as long as the program */
    ~FreeRtosClockDriver() override = default;

    FreeRtosClockDriver(const FreeRtosClockDriver &) = delete;
    FreeRtosClockDriver(FreeRtosClockDriver &&) = delete;
    FreeRtosClockDriver &operator=(const FreeRtosClockDriver &) = delete;
    FreeRtosClockDriver &operator=(FreeRtosClockDriver &&) = delete;

  public:
    /**
     * @brief Start the counter, if not yet, and make the task
     * @note At start-up, before the scheduler of FreeRTOS starts.
     */
    [[nodiscard]] StartResult start(AbsWakeUpListener &listener) override;

    /** @brief Stop calling the listener, once the call in progress, if any, is over */
    void stop() override;

    [[nodiscard]] Duration now() const override;
    void wakeUpAt(std::optional<Duration> deadline) override;
    void lock() override;
    void unlock() override;

    /** @brief Wake up the task: the channel matched */
    void onCompare() override;

  private:
    /** @brief The entry of the task, given the driver */
    static void TaskEntry(void *driver);

    /** @brief The loop of the task: waits for a wake-up, then wakes up the listener */
    [[noreturn]] void run();

  private:
    Tim5Counter &m_counter;
    const Tim5Counter::Channel m_channel;
    AbsWakeUpListener *m_listener{nullptr};
    StaticSemaphore_t m_mutexBuffer{};
    SemaphoreHandle_t m_mutex{nullptr};
    StaticSemaphore_t m_callMutexBuffer{};
    SemaphoreHandle_t m_callMutex{nullptr};
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    TaskHandle_t m_task{nullptr};
};

} // namespace quadrille::time
