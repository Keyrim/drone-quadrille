// imu-board-check: the IMU of the flight controller board, read through the GY-86 on I2C1 and its
// data ready on PA15, and watched on RTT. It logs each change of the state of the IMU and of its
// compass, the values every 100 samples and a counts line every 1000 (rate, samples without values,
// samples missed, stack free), followed by the time between the last two samples, then by the calls
// of the compass over the same samples. Unplug the GY-86 and plug it back to see the IMU lost, then
// recovered.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/drone_imu_config.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/utilities/vector3_math.hpp"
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
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace
{

using quadrille::imu::CompassData;
using quadrille::imu::CompassState;
using quadrille::imu::ImuData;
using quadrille::imu::ImuState;
using quadrille::imu::Vector3;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of imu: the highest below the thread of the timers */
constexpr UBaseType_t IMU_PRIORITY = configMAX_PRIORITIES - 2U;

/** @brief The size of the stack of the object of imu, in bytes: 4 KB, as the task of imu had
 *         before it; its object left 668 words free on the bench of 2026-12-20 (30 s), with this
 *         listener formatting its values in it; kept so because the listener of the flight runs in
 *         it too. The counts line logs what is left */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The samples between two lines of values */
constexpr std::uint32_t VALUES_EVERY = 100;

/** @brief The samples between two lines of the rate of the samples */
constexpr std::uint32_t RATE_EVERY = 1000;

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
 * @brief The listener of the IMU: logs, in the thread of the object of imu, the changes of state,
 *        those of the compass included, the values every VALUES_EVERY samples and the counts lines
 *        every RATE_EVERY, both counted from the last MEASURING
 */
class CheckListener final : public quadrille::imu::AbsImuListener
{
  public:
    /**
     * @brief Constructor
     * @param clock The timer manager of the system clock, for the rate; must outlive the listener
     * @param diag The logs; must outlive the listener
     */
    CheckListener(const act::timer::AbsTimerManager &clock, quadrille::diag::DiagManager &diag)
        : m_clock(clock),
          m_logger(diag.rootLogger().createSubLogger("imu-check"))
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
                m_rateTime = m_clock.now();
                m_lastSampleTime.reset();
                m_field.reset();
                m_compassCalls = 0;
                m_compassWithoutField = 0;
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
        // Shown, never waited for (CPP-22): about 1000 us when the time of a sample is read to the
        // microsecond, at 1 kHz.
        if (m_lastSampleTime.has_value())
        {
            m_lastSpan = data.time - *m_lastSampleTime;
        }
        m_lastSampleTime = data.time;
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
                writeWithNorm(line, "field", "uT", m_field);
            }
        }
        if (m_samples % RATE_EVERY == 0)
        {
            logRate();
        }
    }

    void onCompassData(const CompassData &data) override
    {
        if (!m_compassState.has_value() || *m_compassState != data.state)
        {
            m_compassState = data.state;
            m_logger.info() << "compass: " << quadrille::imu::compassStateName(data.state);
        }
        m_field = data.magneticField;
        ++m_compassCalls;
        if (!data.magneticField.has_value())
        {
            ++m_compassWithoutField;
        }
    }

  private:
    /** @brief Log, over the same span (since the last such line, or since MEASURING for the first
     *         one after it), the samples a second, the samples without values and the samples
     *         missed; then the stack left free in the thread of imu, which runs this call. Then the
     *         time between the last two samples, and the calls of the compass over the span.
     *         Starts the next span. */
    void logRate()
    {
        const std::uint32_t missed = m_manager != nullptr ? m_manager->missedSamples() : 0U;
        const act::os::Clock::time_point now = m_clock.now();
        const std::chrono::duration<float> elapsed =
            std::chrono::duration_cast<std::chrono::duration<float>>(now - m_rateTime);
        m_rateTime = now;
        const float rate =
            elapsed.count() > 0.0F ? static_cast<float>(RATE_EVERY) / elapsed.count() : 0.0F;
        m_logger.info() << "imu: " << rate << " samples/s, " << m_withoutValues
                        << " samples without values, " << missed - m_missedAtLastLine
                        << " samples missed, "
                        << static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr))
                        << " words of stack free";
        m_logger.info() << "imu: " << m_lastSpan.count() << " us between the last two samples";
        m_logger.info() << "compass: " << m_compassCalls << " calls, " << m_compassWithoutField
                        << " without a field";
        m_compassCalls = 0;
        m_compassWithoutField = 0;
        m_withoutValues = 0;
        m_missedAtLastLine = missed;
    }

    const act::timer::AbsTimerManager &m_clock;
    quadrille::diag::Logger m_logger;
    const quadrille::imu::ImuManager *m_manager{nullptr};
    std::optional<ImuState> m_state;
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
    act::os::Clock::time_point m_rateTime;
    /** @brief The time of the last sample since MEASURING, none before the first one */
    std::optional<act::os::Clock::time_point> m_lastSampleTime;
    /** @brief The time between the last two samples */
    act::os::Clock::duration m_lastSpan{0};
    std::optional<CompassState> m_compassState;
    /** @brief The field of the last call of the compass since MEASURING, none before the first */
    std::optional<Vector3> m_field;
    std::uint32_t m_compassCalls{0};
    std::uint32_t m_compassWithoutField{0};
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by main(). The listener and imuManager are made before the init() of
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
quadrille::imu::Pa15DataReady dataReady;
quadrille::imu::Gy86Backend backend{bus, dataReady};
act::ao::ActiveObject<quadrille::imu::ImuEvent, quadrille::imu::ImuManager::QUEUE_CAPACITY>
    imuEvents;
act::os::ThreadStack<IMU_STACK_BYTES> imuStack;
CheckListener listener{timers, diagManager};
/** @brief imu is given its node; nothing is sent */
quadrille::telemetry::SilentTelemetry silentTelemetry{diagManager};
quadrille::imu::ImuManager imuManager{clocks,
                                      diagManager,
                                      silentTelemetry.root(),
                                      imuEvents,
                                      backend,
                                      listener,
                                      quadrille::imu::DRONE_IMU_CONFIG};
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
    // (CPP-21). Then the object of imu, the timers, and the scheduler last: a static active object
    // is started before the scheduler, which leaves the interrupts masked until then.
    // The counter of the time first, which the timers would start only later: the logs read it
    // from the first one.
    timeCounter.start();
    if (!diagManager.init())
    {
        halt();
    }
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    // The bus is set up before imu uses it (CPP-21).
    if (bus.init() != quadrille::i2c::I2c1Bus::InitResult::OK)
    {
        logger.error() << "imu-board-check: the clock of APB1 does not allow the I2C fast mode";
        halt();
    }
    listener.setManager(imuManager);
    if (!imuManager.init())
    {
        logger.error() << "imu-board-check: imu did not start";
        halt();
    }
    imuEvents.start(imuManager, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    logger.info() << "imu-board-check started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
