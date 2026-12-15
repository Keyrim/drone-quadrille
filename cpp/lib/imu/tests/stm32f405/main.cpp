// imu-board-check: the IMU of the flight controller board, read through the GY-86 on I2C1 and its
// data ready on PA15, and watched on RTT. It logs each change of the state of the IMU, the values
// every 100 samples and a counts line every 1000 (rate, samples without values, samples missed,
// stack free). Unplug the GY-86 and plug it back to see the IMU lost, then recovered.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/imu_task.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/imu_state.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/types/clocks.hpp"
#include "worker/stm32f405/freertos_worker.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace
{

using quadrille::imu::ImuData;
using quadrille::imu::ImuState;
using quadrille::imu::Vector3;

/** @brief The depth of the stack of the start-up task, in words: 4 KB */
constexpr std::size_t START_STACK_DEPTH = 1024;

/** @brief The priority of the start-up task: below the task of imu, which may run its first turn
 *         while the task starts it */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The samples between two lines of values */
constexpr std::uint32_t VALUES_EVERY = 100;

/** @brief The samples between two lines of the rate of the samples */
constexpr std::uint32_t RATE_EVERY = 1000;

/** @brief Get the norm of a vector */
float norm(const Vector3 &vector)
{
    return std::sqrt((vector.x * vector.x) + (vector.y * vector.y) + (vector.z * vector.z));
}

/**
 * @brief Write a vector, or `none` when it is absent
 * @param stream The stream of the log
 * @param name What the vector is
 * @param unit Its unit
 * @param vector The vector, if measured
 */
template <typename TStream>
void write(TStream &stream,
           const char *name,
           const char *unit,
           const std::optional<Vector3> &vector)
{
    stream << ' ' << name;
    if (!vector.has_value())
    {
        stream << " none";
        return;
    }
    stream << " (" << vector->x << ", " << vector->y << ", " << vector->z << ") " << unit;
}

/**
 * @brief Write a vector and its norm, or `none` when it is absent
 * @param stream The stream of the log
 * @param name What the vector is
 * @param unit Its unit
 * @param vector The vector, if measured
 */
template <typename TStream>
void writeWithNorm(TStream &stream,
                   const char *name,
                   const char *unit,
                   const std::optional<Vector3> &vector)
{
    write(stream, name, unit, vector);
    if (vector.has_value())
    {
        stream << " norm " << norm(*vector);
    }
}

/**
 * @brief The listener of the IMU: logs, in the task of imu, the changes of state, the values
 *        every VALUES_EVERY samples and the counts line every RATE_EVERY, both counted from the
 *        last MEASURING
 */
class CheckListener final : public quadrille::imu::AbsImuListener
{
  public:
    /**
     * @brief Constructor
     * @param time The time, for the clock of the rate; must outlive the listener
     * @param diag The logs; must outlive the listener
     * @param worker The worker of imu, for its stack; must outlive the listener
     */
    CheckListener(const quadrille::time::TimeManager &time,
                  quadrille::diag::DiagManager &diag,
                  const quadrille::worker::FreeRtosWorker &worker)
        : m_time(time),
          m_logger(diag.rootLogger().createSubLogger("imu-check")),
          m_worker(worker)
    {
    }

    /**
     * @brief Gives the manager, for the samples it missed; set once, before it starts
     * @note A setter, not a parameter of the constructor: the manager is made with this listener,
     *       so the listener is made first, without it.
     */
    void setManager(const quadrille::imu::ImuManager &manager)
    {
        m_manager = &manager;
    }

    void onImuData(const ImuData &data) override
    {
        if (!m_state.has_value() || *m_state != data.state)
        {
            m_state = data.state;
            m_logger.info() << "imu: " << quadrille::imu::imuStateName(data.state);
            if (data.state == ImuState::MEASURING)
            {
                // The counts are made from here: not from the start of the program, nor across
                // the time the IMU was lost.
                m_samples = 0;
                m_withoutValues = 0;
                m_missedAtLastLine = m_manager != nullptr ? m_manager->missedSamples() : 0U;
                m_rateTime = m_time.now<quadrille::time::SystemClock>();
            }
            return;
        }
        if (data.state != ImuState::MEASURING)
        {
            return;
        }
        ++m_samples;
        if (!data.measures.angularRate.has_value())
        {
            ++m_withoutValues;
        }
        if (m_samples % VALUES_EVERY == 0)
        {
            // Two lines, each written at the end of its block: one line would pass LINE_SIZE at
            // the widest values, and be cut.
            {
                auto line = m_logger.info();
                line << "imu:";
                write(line, "rate", "rad/s", data.measures.angularRate);
                writeWithNorm(line, "accel", "m/s2", data.measures.acceleration);
            }
            {
                auto line = m_logger.info();
                line << "imu:";
                writeWithNorm(line, "field", "uT", data.measures.magneticField);
            }
        }
        if (m_samples % RATE_EVERY == 0)
        {
            logRate();
        }
    }

  private:
    /** @brief Log, over the same span (since the last such line, or since MEASURING for the first
     *         one after it), the samples a second, the samples without values and the samples
     *         missed; then the stack left free in the task of imu. Starts the next span. */
    void logRate()
    {
        const std::uint32_t missed = m_manager != nullptr ? m_manager->missedSamples() : 0U;
        const auto now = m_time.now<quadrille::time::SystemClock>();
        const std::chrono::duration<float> elapsed =
            std::chrono::duration_cast<std::chrono::duration<float>>(now - m_rateTime);
        m_rateTime = now;
        const float rate =
            elapsed.count() > 0.0F ? static_cast<float>(RATE_EVERY) / elapsed.count() : 0.0F;
        m_logger.info() << "imu: " << rate << " samples/s, " << m_withoutValues
                        << " samples without values, " << missed - m_missedAtLastLine
                        << " samples missed, " << m_worker.minimumFreeStackWords()
                        << " words of stack free";
        m_withoutValues = 0;
        m_missedAtLastLine = missed;
    }

    const quadrille::time::TimeManager &m_time;
    quadrille::diag::Logger m_logger;
    const quadrille::worker::FreeRtosWorker &m_worker;
    const quadrille::imu::ImuManager *m_manager{nullptr};
    std::optional<ImuState> m_state;
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
    quadrille::time::TimePoint<quadrille::time::SystemClock> m_rateTime;
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by the start-up task once it runs. The listener and imuManager are made
// before the init() of timeManager and diagManager, in main(): their constructors only create a
// logger and countdowns, which need neither manager started.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemClockDriver{timeCounter,
                                                       quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalClockDriver{timeCounter,
                                                        quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
quadrille::i2c::I2c1Bus bus;
quadrille::imu::Pa15DataReady dataReady;
quadrille::imu::Gy86Backend backend{bus, dataReady};
std::array<StackType_t, quadrille::imu::IMU_STACK_DEPTH> imuStack{};
quadrille::worker::FreeRtosWorker imuWorker{"imu", quadrille::imu::IMU_TASK_PRIORITY, imuStack};
CheckListener listener{timeManager, diagManager, imuWorker};
quadrille::imu::ImuManager imuManager{timeManager, diagManager, imuWorker, backend, listener};
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief Start imu, once the scheduler runs: its task is made, and its first probe runs */
void startImu()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    // The bus is set up before imu uses it (CPP-21).
    if (bus.init() != quadrille::i2c::I2c1Bus::InitResult::OK)
    {
        logger.error() << "imu-board-check: the clock of APB1 does not allow the I2C fast mode";
        return;
    }
    listener.setManager(imuManager);
    if (!imuManager.init())
    {
        logger.error() << "imu-board-check: imu did not start";
        return;
    }
    logger.info() << "imu-board-check started";
}

/** @brief The start-up task: starts imu, then blocks for ever, while the task of imu runs */
void startTask(void * /*unused*/)
{
    startImu();
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). imu is started by the start-up task.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    xTaskCreateStatic(&startTask,
                      "start",
                      START_STACK_DEPTH,
                      nullptr,
                      START_PRIORITY,
                      startStack.data(),
                      &startTaskBuffer);
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    for (;;)
    {
    }
}
