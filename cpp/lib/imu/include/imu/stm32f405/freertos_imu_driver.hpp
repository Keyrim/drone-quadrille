#pragma once

#include "imu/services/abs_imu_driver.hpp"

#include <FreeRTOS.h>
#include <task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::imu
{

class AbsImuDriverListener;

/**
 * @brief The driver of imu on the flight controller board: a FreeRTOS task woken up by a task
 *        notification
 * @note Made at start-up and never destroyed. Its task has the priority of the receive tasks of
 *       the links, below the tasks of the clocks.
 */
class FreeRtosImuDriver final : public AbsImuDriver
{
  public:
    /** @brief The depth of the stack of the task, in words: 4 KB. At most 346 words used on the
     *         bench (678 free, 120 s), with the listener of imu-board-check formatting its
     *         values in this task; kept at 1024 because the listener of the flight runs in this
     *         task too */
    static constexpr std::size_t STACK_DEPTH = 1024;

  public:
    /** @brief Constructor; the task is made by start() */
    FreeRtosImuDriver() = default;

    /** @brief Never destroyed: lives as long as the program */
    ~FreeRtosImuDriver() override = default;

    FreeRtosImuDriver(const FreeRtosImuDriver &) = delete;
    FreeRtosImuDriver(FreeRtosImuDriver &&) = delete;
    FreeRtosImuDriver &operator=(const FreeRtosImuDriver &) = delete;
    FreeRtosImuDriver &operator=(FreeRtosImuDriver &&) = delete;

  public:
    /** @copydoc AbsImuDriver::start
     *  @note Before the scheduler of FreeRTOS starts, or from a task; at the priority
     *        configMAX_PRIORITIES - 2. */
    [[nodiscard]] StartResult start(AbsImuDriverListener &listener) override;

    /** @brief Notify the task */
    void wakeUp() override;

    /** @brief Notify the task from an interrupt, and switch to it if it is the most urgent */
    void wakeUpFromInterrupt() override;

    /**
     * @brief Get the least stack the task has ever left free
     * @return The words, 0 when the task is not made
     */
    [[nodiscard]] std::uint32_t minimumFreeStackWords() const;

  private:
    /**
     * @brief The entry of the task, given the driver
     * @param driver The driver, as the task creation gives it
     */
    static void TaskEntry(void *driver);

    /** @brief The loop of the task: waits for a notification, then calls the listener */
    [[noreturn]] void run();

  private:
    AbsImuDriverListener *m_listener{nullptr};
    std::array<StackType_t, STACK_DEPTH> m_stack{};
    StaticTask_t m_taskBuffer{};
    std::atomic<TaskHandle_t> m_task{nullptr};
};

} // namespace quadrille::imu
