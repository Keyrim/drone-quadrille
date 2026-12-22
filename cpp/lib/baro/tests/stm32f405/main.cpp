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
#include "baro/types/baro_event.hpp"
#include "baro/types/baro_state.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "i2c/services/i2c_bus_port.hpp"
#include "i2c/services/shared_i2c_bus.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/services/abs_data_ready_listener.hpp"
#include "imu/services/abs_data_ready_pin.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/drone_imu_config.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "silent_telemetry.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_os/critical_section.hpp>
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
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
using quadrille::imu::CompassData;
using quadrille::imu::ImuData;
using quadrille::imu::ImuState;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of imu: the highest below the thread of the timers */
constexpr UBaseType_t IMU_PRIORITY = configMAX_PRIORITIES - 2U;

/** @brief The size of the stack of the object of imu, in bytes */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The priority of the object of baro: just below the one of imu, whose reads pace the
 *         control loop */
constexpr UBaseType_t BARO_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the object of baro, in bytes: 4 KB, as the task of baro had
 *         before it; its object left 682 to 709 words free on the bench of 2026-12-20 (three runs
 *         of 20 to 30 s); the counts line logs what is left */
constexpr std::size_t BARO_STACK_BYTES = 4096;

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
     * @param clock The timer manager of the system clock; must outlive it
     */
    TimedDataReady(quadrille::imu::AbsDataReadyPin &pin, const act::timer::AbsTimerManager &clock)
        : m_pin(pin),
          m_clock(clock)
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
        m_last.store(Microseconds(m_clock));
        if (m_listener != nullptr)
        {
            m_listener->onDataReady();
        }
    }

  public:
    /**
     * @brief Get the system time, in microseconds cut to 32 bits
     * @param clock The timer manager of the system clock
     */
    [[nodiscard]] static std::uint32_t Microseconds(const act::timer::AbsTimerManager &clock)
    {
        const auto now = clock.now().time_since_epoch();
        return static_cast<std::uint32_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(now).count());
    }

  private:
    quadrille::imu::AbsDataReadyPin &m_pin;
    const act::timer::AbsTimerManager &m_clock;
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
     * @param clock The timer manager of the system clock, for the rate and the delay; must
     *              outlive the listener
     * @param diag The logs; must outlive the listener
     * @param dataReady The data ready of imu, for the time of its last edge; must outlive the
     *        listener
     */
    ImuCheckListener(const act::timer::AbsTimerManager &clock,
                     quadrille::diag::DiagManager &diag,
                     const TimedDataReady &dataReady)
        : m_clock(clock),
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
                m_rateTime = m_clock.now();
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
            TimedDataReady::Microseconds(m_clock) - m_dataReady.lastMicroseconds();
        m_longestDelay = std::max(delay, m_longestDelay);
        if (m_samples % IMU_RATE_EVERY == 0)
        {
            logRate();
        }
    }

    /** @brief Nothing: the compass is read in the step of its sample, whose delay is measured */
    void onCompassData(const CompassData & /*data*/) override
    {
    }

  private:
    /** @brief Log, over the same span (since the last such line, or since MEASURING for the first
     *         one after it), the samples a second, the samples without values, the samples missed
     *         and the longest delay; then the stack left free in the thread of imu, which runs this
     *         call. Starts the next span. */
    void logRate()
    {
        const std::uint32_t missed = m_manager != nullptr ? m_manager->missedSamples() : 0U;
        const act::os::Clock::time_point now = m_clock.now();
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

    const act::timer::AbsTimerManager &m_clock;
    quadrille::diag::Logger m_logger;
    const TimedDataReady &m_dataReady;
    const quadrille::imu::ImuManager *m_manager{nullptr};
    std::optional<ImuState> m_state;
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
    std::uint32_t m_longestDelay{0}; ///< In microseconds
    act::os::Clock::time_point m_rateTime;
};

/**
 * @brief The listener of baro: logs, in the thread of the object of baro, the changes of state,
 *        with the address of the chip at MEASURING, and every BARO_VALUES_EVERY samples the
 *        values, what it missed and the stack left free, counted from the last MEASURING
 */
class BaroCheckListener final : public quadrille::baro::AbsBaroListener
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the listener
     * @param backend The backend of baro, for the address it found; must outlive the listener
     */
    BaroCheckListener(quadrille::diag::DiagManager &diag,
                      const quadrille::baro::Bmp581Backend &backend)
        : m_logger(diag.rootLogger().createSubLogger("baro-check")),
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
     *         samples missed; then the stack left free in the thread of baro, which runs this
     *         call. Starts the next span.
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
             << static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr))
             << " words of stack free";
        m_withoutValues = 0;
        m_missedAtLastLine = missed;
    }

    quadrille::diag::Logger m_logger;
    const quadrille::baro::Bmp581Backend &m_backend;
    const quadrille::baro::BaroManager *m_manager{nullptr};
    std::optional<BaroState> m_state;
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by main(). The listeners and the managers are made before the init() of
// diagManager: their constructors only create loggers, timers and groups of telemetry, which do not
// need it started.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the board, given for both clocks */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
quadrille::i2c::I2c1Bus bus;
// The section of the arbiter: its own, never the one of the bus.
act::os::CriticalSection guard;
quadrille::i2c::SharedI2cBus shared{bus, guard};
// imu takes the first port, so that it goes first when both want the bus.
quadrille::i2c::I2cBusPort imuPort{shared};
quadrille::i2c::I2cBusPort baroPort{shared};
quadrille::imu::Pa15DataReady pa15;
TimedDataReady dataReady{pa15, timers};
quadrille::imu::Gy86Backend gy86{imuPort, dataReady};
act::ao::ActiveObject<quadrille::imu::ImuEvent, quadrille::imu::ImuManager::QUEUE_CAPACITY>
    imuEvents;
act::os::ThreadStack<IMU_STACK_BYTES> imuStack;
ImuCheckListener imuListener{timers, diagManager, dataReady};
/** @brief imu and baro are given their node; nothing is sent */
quadrille::telemetry::SilentTelemetry silentTelemetry{diagManager};
quadrille::imu::ImuManager imuManager{clocks,
                                      diagManager,
                                      silentTelemetry.root(),
                                      imuEvents,
                                      gy86,
                                      imuListener,
                                      quadrille::imu::DRONE_IMU_CONFIG};
quadrille::baro::Bmp581Backend bmp581{baroPort};
act::ao::ActiveObject<quadrille::baro::BaroEvent, quadrille::baro::BaroManager::QUEUE_CAPACITY>
    baroEvents;
act::os::ThreadStack<BARO_STACK_BYTES> baroStack;
BaroCheckListener baroListener{diagManager, bmp581};
quadrille::baro::BaroManager baroManager{
    clocks, diagManager, silentTelemetry.root(), baroEvents, bmp581, baroListener};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief Stop here, for good: the start-up failed */
[[noreturn]] void halt()
{
    for (;;)
    {
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Then the objects of imu and baro, the timers, and the scheduler last: a static
    // active object is started before the scheduler, which leaves the interrupts masked until
    // then.
    // The counter of the time first, which the timers would start only later: the logs read it
    // from the first one.
    timeCounter.start();
    if (!diagManager.init())
    {
        halt();
    }
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    // The bus is set up before imu and baro use it (CPP-21).
    if (bus.init() != quadrille::i2c::I2c1Bus::InitResult::OK)
    {
        logger.error() << "baro-board-check: the clock of APB1 does not allow the I2C fast mode";
        halt();
    }
    imuListener.setManager(imuManager);
    baroListener.setManager(baroManager);
    if (!imuManager.init())
    {
        logger.error() << "baro-board-check: imu did not start";
        halt();
    }
    if (!baroManager.init())
    {
        logger.error() << "baro-board-check: baro did not start";
        halt();
    }
    imuEvents.start(imuManager, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});
    baroEvents.start(baroManager, {.name = "baro", .priority = BARO_PRIORITY, .stack = baroStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    logger.info() << "baro-board-check started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
