// baro-board-check: imu and baro of the flight controller board, run together on the I2C1 bus they
// share through an arbiter, and watched on RTT. imu is read through the GY-86 and its data ready on
// PA15, baro through the BMP581 on a timer. It logs each change of state, a counts line of imu
// every 1000 samples (rate, samples without values, samples missed, longest delay from the data
// ready to the read of the sample, stack free), and a line of baro every 50 (values, then the same
// counts), each line over the span since the one before. Unplug a sensor and plug it back to see it
// lost, then recovered, while the other goes on. The longest delay is measured from the last data
// ready edge, so it cannot show much more than one period (about 1 ms): a later listener reads
// small, and a read that overran the next edge shows as a missed sample.

#include "baro/models/baro_data.hpp"
#include "baro/services/abs_baro_listener.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/services/bmp581_backend.hpp"
#include "baro/stm32f405/freertos_baro_driver.hpp"
#include "baro/types/baro_state.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "i2c/services/i2c_bus_port.hpp"
#include "i2c/services/shared_i2c_bus.hpp"
#include "i2c/stm32f405/basepri_bus_guard.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/services/abs_data_ready_listener.hpp"
#include "imu/services/abs_data_ready_pin.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace
{

using quadrille::baro::BaroData;
using quadrille::baro::BaroState;
using quadrille::imu::ImuData;
using quadrille::imu::ImuState;

/** @brief The depth of the stack of the start-up task, in words: 4 KB */
constexpr std::size_t START_STACK_DEPTH = 1024;

/** @brief The priority of the start-up task: below the tasks of imu and baro, which may run their
 *         first turn while the task starts them */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of imu: the highest below the thread of the timers */
constexpr UBaseType_t IMU_PRIORITY = configMAX_PRIORITIES - 2U;

/** @brief The size of the stack of the object of imu, in bytes */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The samples of imu between two lines of its rate */
constexpr std::uint32_t IMU_RATE_EVERY = 1000;

/** @brief The samples of baro between two lines of its values */
constexpr std::uint32_t BARO_VALUES_EVERY = 50;

/** @brief The digits of a hexadecimal number */
constexpr std::string_view HEX_DIGITS = "0123456789ABCDEF";
/** @brief The bits of a hexadecimal digit */
constexpr std::uint32_t NIBBLE_MASK = 0x0FU;

/**
 * @brief The data ready of imu, with the system time of its last edge
 * @note Between the pin and the manager of imu: it stores the time of each edge, from the
 *       interrupt, so that the listener of imu measures the delay from the edge to its sample.
 */
class TimedDataReady final : public quadrille::imu::AbsDataReadyPin,
                             private quadrille::imu::AbsDataReadyListener
{
  public:
    /**
     * @brief Constructor
     * @param pin The pin, which this class listens to; must outlive it
     * @param time The time, for the system clock; must outlive it
     */
    TimedDataReady(quadrille::imu::AbsDataReadyPin &pin, const quadrille::time::TimeManager &time)
        : m_pin(pin),
          m_time(time)
    {
    }

    ~TimedDataReady() override = default;

    TimedDataReady(const TimedDataReady &) = delete;
    TimedDataReady(TimedDataReady &&) = delete;
    TimedDataReady &operator=(const TimedDataReady &) = delete;
    TimedDataReady &operator=(TimedDataReady &&) = delete;

  public:
    /** @brief Keep the listener, and start the pin with this class as its listener */
    [[nodiscard]] StartResult start(quadrille::imu::AbsDataReadyListener &listener) override
    {
        m_listener = &listener; // before the pin, which may call onDataReady() at once
        return m_pin.start(*this);
    }

    /**
     * @brief Get the system time of the last data ready
     * @return The microseconds, cut to 32 bits: a delay is the difference of two such values in
     *         std::uint32_t, right across the wrap
     */
    [[nodiscard]] std::uint32_t lastMicroseconds() const
    {
        return m_last.load();
    }

  private:
    /** @brief Store the system time, then pass the data ready on; called from the interrupt */
    void onDataReady() override
    {
        m_last.store(Microseconds(m_time));
        if (m_listener != nullptr)
        {
            m_listener->onDataReady();
        }
    }

  public:
    /**
     * @brief Get the system time, in microseconds cut to 32 bits
     * @param time The time
     */
    [[nodiscard]] static std::uint32_t Microseconds(const quadrille::time::TimeManager &time)
    {
        const auto now = time.now<quadrille::time::SystemClock>().time_since_epoch();
        return static_cast<std::uint32_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(now).count());
    }

  private:
    quadrille::imu::AbsDataReadyPin &m_pin;
    const quadrille::time::TimeManager &m_time;
    quadrille::imu::AbsDataReadyListener *m_listener{nullptr}; ///< Told at each edge
    std::atomic<std::uint32_t> m_last{0};
};

/**
 * @brief The listener of imu: logs, in the thread of the object of imu, the changes of state, and
 *        every IMU_RATE_EVERY samples the counts line: its rate, what it missed, and the longest
 *        delay from the data ready to the sample, counted from the last MEASURING
 */
class ImuCheckListener final : public quadrille::imu::AbsImuListener
{
  public:
    /**
     * @brief Constructor
     * @param time The time, for the clock of the rate and the delay; must outlive the listener
     * @param diag The logs; must outlive the listener
     * @param dataReady The data ready of imu, for the time of its last edge; must outlive the
     *        listener
     */
    ImuCheckListener(const quadrille::time::TimeManager &time,
                     quadrille::diag::DiagManager &diag,
                     const TimedDataReady &dataReady)
        : m_time(time),
          m_logger(diag.rootLogger().createSubLogger("imu-check")),
          m_dataReady(dataReady)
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
                m_longestDelay = 0;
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
        // The system time of the call, never the logical time of the sample (CPP-22).
        const std::uint32_t delay =
            TimedDataReady::Microseconds(m_time) - m_dataReady.lastMicroseconds();
        m_longestDelay = std::max(delay, m_longestDelay);
        if (m_samples % IMU_RATE_EVERY == 0)
        {
            logRate();
        }
    }

  private:
    /** @brief Log, over the same span (since the last such line, or since MEASURING for the first
     *         one after it), the samples a second, the samples without values, the samples missed
     *         and the longest delay; then the stack left free in the thread of imu, which runs this
     *         call. Starts the next span. */
    void logRate()
    {
        const std::uint32_t missed = m_manager != nullptr ? m_manager->missedSamples() : 0U;
        const auto now = m_time.now<quadrille::time::SystemClock>();
        const std::chrono::duration<float> elapsed =
            std::chrono::duration_cast<std::chrono::duration<float>>(now - m_rateTime);
        m_rateTime = now;
        const float rate =
            elapsed.count() > 0.0F ? static_cast<float>(IMU_RATE_EVERY) / elapsed.count() : 0.0F;
        m_logger.info() << "imu: " << rate << " samples/s, " << m_withoutValues
                        << " without values, " << missed - m_missedAtLastLine << " missed, "
                        << "longest delay " << m_longestDelay << " us, "
                        << static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr))
                        << " words of stack free";
        m_withoutValues = 0;
        m_missedAtLastLine = missed;
        m_longestDelay = 0;
    }

    const quadrille::time::TimeManager &m_time;
    quadrille::diag::Logger m_logger;
    const TimedDataReady &m_dataReady;
    const quadrille::imu::ImuManager *m_manager{nullptr};
    std::optional<ImuState> m_state;
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
    std::uint32_t m_longestDelay{0}; ///< In microseconds
    quadrille::time::TimePoint<quadrille::time::SystemClock> m_rateTime;
};

/**
 * @brief The listener of baro: logs, in the task of baro, the changes of state, with the address
 *        of the chip at MEASURING, and every BARO_VALUES_EVERY samples the values, what it missed
 *        and the stack left free, counted from the last MEASURING
 */
class BaroCheckListener final : public quadrille::baro::AbsBaroListener
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the listener
     * @param driver The driver of baro, for its stack; must outlive the listener
     * @param backend The backend of baro, for the address it found; must outlive the listener
     */
    BaroCheckListener(quadrille::diag::DiagManager &diag,
                      const quadrille::baro::FreeRtosBaroDriver &driver,
                      const quadrille::baro::Bmp581Backend &backend)
        : m_logger(diag.rootLogger().createSubLogger("baro-check")),
          m_driver(driver),
          m_backend(backend)
    {
    }

    /**
     * @brief Gives the manager, for the samples it missed; set once, before it starts
     * @note A setter, not a parameter of the constructor: the manager is made with this listener,
     *       so the listener is made first, without it.
     */
    void setManager(const quadrille::baro::BaroManager &manager)
    {
        m_manager = &manager;
    }

    void onBaroData(const BaroData &data) override
    {
        if (!m_state.has_value() || *m_state != data.state)
        {
            m_state = data.state;
            if (data.state == BaroState::MEASURING)
            {
                logMeasuring();
                // The counts are made from here: not across the time the barometer was lost.
                m_samples = 0;
                m_withoutValues = 0;
                m_missedAtLastLine = m_manager != nullptr ? m_manager->missedSamples() : 0U;
            }
            else
            {
                m_logger.info() << "baro: " << quadrille::baro::baroStateName(data.state);
            }
            return;
        }
        if (data.state != BaroState::MEASURING)
        {
            return;
        }
        ++m_samples;
        if (!data.measures.pressure.has_value())
        {
            ++m_withoutValues;
        }
        if (m_samples % BARO_VALUES_EVERY == 0)
        {
            logValues(data);
        }
    }

  private:
    /** @brief Log MEASURING, with the address where the chip answered */
    void logMeasuring()
    {
        auto line = m_logger.info();
        line << "baro: " << quadrille::baro::baroStateName(BaroState::MEASURING) << " at ";
        const std::optional<std::uint8_t> address = m_backend.address();
        if (!address.has_value())
        {
            line << "no address"; // not expected: the probe that found the chip set it
            return;
        }
        line << "0x" << HEX_DIGITS[(*address >> 4U) & NIBBLE_MASK]
             << HEX_DIGITS[*address & NIBBLE_MASK];
    }

    /** @brief Log the values of a sample; then, over the same span (since the last such line, or
     *         since MEASURING for the first one after it), the samples without values and the
     *         samples missed; then the stack left free in the task of baro. Starts the next span.
     */
    void logValues(const BaroData &data)
    {
        const std::uint32_t missed = m_manager != nullptr ? m_manager->missedSamples() : 0U;
        auto line = m_logger.info();
        line << "baro: ";
        if (data.measures.pressure.has_value())
        {
            line << *data.measures.pressure << " Pa, ";
        }
        else
        {
            line << "none Pa, ";
        }
        if (data.measures.temperature.has_value())
        {
            line << *data.measures.temperature << " C, ";
        }
        else
        {
            line << "none C, ";
        }
        line << m_withoutValues << " without values, " << missed - m_missedAtLastLine << " missed, "
             << m_driver.minimumFreeStackWords() << " words of stack free";
        m_withoutValues = 0;
        m_missedAtLastLine = missed;
    }

    quadrille::diag::Logger m_logger;
    const quadrille::baro::FreeRtosBaroDriver &m_driver;
    const quadrille::baro::Bmp581Backend &m_backend;
    const quadrille::baro::BaroManager *m_manager{nullptr};
    std::optional<BaroState> m_state;
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by the start-up task once it runs, but the timers, started by main(). The
// listeners and the managers are made before the init() of timeManager and diagManager, in main():
// their constructors only create a logger, countdowns and timers, which need neither manager
// started.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemClockDriver{timeCounter,
                                                       quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalClockDriver{timeCounter,
                                                        quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
quadrille::i2c::I2c1Bus bus;
quadrille::i2c::BasepriBusGuard guard;
quadrille::i2c::SharedI2cBus shared{bus, guard};
// imu takes the first port, so that it goes first when both want the bus.
quadrille::i2c::I2cBusPort imuPort{shared};
quadrille::i2c::I2cBusPort baroPort{shared};
quadrille::imu::Pa15DataReady pa15;
TimedDataReady dataReady{pa15, timeManager};
quadrille::imu::Gy86Backend gy86{imuPort, dataReady};
act::ao::ActiveObject<quadrille::imu::ImuEvent, quadrille::imu::ImuManager::QUEUE_CAPACITY>
    imuEvents;
act::os::ThreadStack<IMU_STACK_BYTES> imuStack;
ImuCheckListener imuListener{timeManager, diagManager, dataReady};
quadrille::imu::ImuManager imuManager{
    {.system = timers, .logical = timers}, diagManager, imuEvents, gy86, imuListener};
quadrille::baro::Bmp581Backend bmp581{baroPort};
quadrille::baro::FreeRtosBaroDriver baroDriver;
BaroCheckListener baroListener{diagManager, baroDriver, bmp581};
quadrille::baro::BaroManager baroManager{
    timeManager, diagManager, baroDriver, bmp581, baroListener};
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief Start imu then baro, once the scheduler runs: the object of imu and the task of baro are
 *         started, and their first probes run */
void startSensors()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    // The bus is set up before imu and baro use it (CPP-21).
    if (bus.init() != quadrille::i2c::I2c1Bus::InitResult::OK)
    {
        logger.error() << "baro-board-check: the clock of APB1 does not allow the I2C fast mode";
        return;
    }
    imuListener.setManager(imuManager);
    baroListener.setManager(baroManager);
    if (!imuManager.init())
    {
        logger.error() << "baro-board-check: imu did not start";
        return;
    }
    imuEvents.start(imuManager, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});
    if (!baroManager.init())
    {
        logger.error() << "baro-board-check: baro did not start";
        return;
    }
    logger.info() << "baro-board-check started";
}

/** @brief The start-up task: starts imu and baro, then blocks for ever, while their tasks run */
void startTask(void * /*unused*/)
{
    startSensors();
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). imu and baro are started by the start-up task; the timers, here, before the
    // scheduler.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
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
