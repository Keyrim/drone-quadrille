// imu-calibration-record: records on RTT what the calibration of the IMU is computed from
// (scripts/calibrate-imu.sh): the measures of the sensors as they give them, neither corrected nor
// turned. A line every two turns of the compass, 28 ms:
//
//   CAL <time, us> <samples> <angular rate x y z, 1e-4 rad/s> <acceleration x y z, 1e-3 m/s^2>
//       <field x y z, 1e-2 uT>
//
// The field is `none` when an axis of the compass overflowed, and `lost` when it did not answer.
//
// The rate and the acceleration are the means over the samples since the line before, and the
// field is the last one: the turn of the board between two lines is not lost, and the lines fit
// the throughput of the RTT. A line lost shows: its time is later than its samples say.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/compass_state.hpp"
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
#include <act_os/thread.hpp>

#include <cmath>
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

/** @brief The size of the stack of the object of imu, in bytes: as in imu-board-check, whose
 *         listener writes longer lines in it */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The turns of the compass between two lines */
constexpr std::uint32_t LINE_EVERY = 2;

constexpr float RATE_COUNTS = 10000.0F;        ///< The counts of a line in 1 rad/s
constexpr float ACCELERATION_COUNTS = 1000.0F; ///< The counts of a line in 1 m/s^2
constexpr float FIELD_COUNTS = 100.0F;         ///< The counts of a line in 1 uT

/** @brief Add a vector to a sum */
void add(Vector3 &sum, const Vector3 &vector)
{
    sum.x += vector.x;
    sum.y += vector.y;
    sum.z += vector.z;
}

/**
 * @brief Write a vector in counts, each after a space
 * @param stream The stream of the log
 * @param vector The vector
 * @param counts The counts in one unit
 */
template <typename TStream>
void write(TStream &stream, const Vector3 &vector, float counts)
{
    stream << ' ' << static_cast<std::int32_t>(std::lround(vector.x * counts)) << ' '
           << static_cast<std::int32_t>(std::lround(vector.y * counts)) << ' '
           << static_cast<std::int32_t>(std::lround(vector.z * counts));
}

/** @brief The listener of the IMU: writes the lines, in the thread of the object of imu, and the
 *         changes of state */
class RecordListener final : public quadrille::imu::AbsImuListener
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the listener
     */
    explicit RecordListener(quadrille::diag::DiagManager &diag)
        : m_logger(diag.rootLogger().createSubLogger("imu-record"))
    {
    }

    void onImuData(const ImuData &data) override
    {
        if (!m_state.has_value() || *m_state != data.state)
        {
            m_state = data.state;
            m_logger.info() << "imu: " << quadrille::imu::imuStateName(data.state);
            startSpan();
            return;
        }
        if (data.measures.angularRate.has_value() && data.measures.acceleration.has_value())
        {
            add(m_rate, *data.measures.angularRate);
            add(m_acceleration, *data.measures.acceleration);
            ++m_samples;
        }
    }

    void onCompassData(const CompassData &data) override
    {
        ++m_turns;
        if (m_turns < LINE_EVERY || m_samples == 0)
        {
            return;
        }
        const auto samples = static_cast<float>(m_samples);
        {
            auto line = m_logger.info();
            line << "CAL " << static_cast<std::int64_t>(data.time.time_since_epoch().count()) << ' '
                 << m_samples;
            write(line, m_rate, RATE_COUNTS / samples);
            write(line, m_acceleration, ACCELERATION_COUNTS / samples);
            if (data.magneticField.has_value())
            {
                write(line, *data.magneticField, FIELD_COUNTS);
            }
            else
            {
                line << (data.state == CompassState::MEASURING ? " none" : " lost");
            }
        }
        startSpan();
    }

  private:
    /** @brief Forget the samples summed: the next line starts here */
    void startSpan()
    {
        m_rate = {};
        m_acceleration = {};
        m_samples = 0;
        m_turns = 0;
    }

    quadrille::diag::Logger m_logger;
    std::optional<ImuState> m_state;
    Vector3 m_rate;         ///< The sum of the angular rates since the last line
    Vector3 m_acceleration; ///< The sum of the accelerations since the last line
    std::uint32_t m_samples{0};
    std::uint32_t m_turns{0};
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
RecordListener listener{diagManager};
/** @brief imu is given its node; nothing is sent */
quadrille::telemetry::SilentTelemetry silentTelemetry{diagManager};
quadrille::imu::ImuManager imuManager{clocks,
                                      diagManager,
                                      silentTelemetry.root(),
                                      imuEvents,
                                      backend,
                                      listener,
                                      quadrille::imu::ImuConfig{}};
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
        logger.error()
            << "imu-calibration-record: the clock of APB1 does not allow the I2C fast mode";
        halt();
    }
    if (!imuManager.init())
    {
        logger.error() << "imu-calibration-record: imu did not start";
        halt();
    }
    imuEvents.start(imuManager, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    logger.info() << "imu-calibration-record started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
