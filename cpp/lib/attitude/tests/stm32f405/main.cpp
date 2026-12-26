// attitude-board-check: the attitude of the drone, from the GY-86 of the flight controller board,
// watched on RTT. imu and attitude each run in the thread of their object. attitude gives its
// thrusts to motor, which nothing releases, over an ESC that sends nothing: no motor can turn. The
// loop of attitude logs, every 100 turns, the state of the attitude, the roll, the pitch, the
// heading and what the heading follows; and, every 1000, the samples missed and without values, the
// samples written over, the turns without sample, the longest turn, the longest delay from a sample
// to the end of its turn, the stack left in both threads, then the offset of the gyroscope it
// learnt. Turn the board by hand to see the angles follow.

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/types/heading_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "esc/services/esc_manager.hpp"
#include "i2c/stm32f405/i2c1_bus.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/stm32f405/drone_imu_config.hpp"
#include "imu/stm32f405/pa15_data_ready.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "motor/services/motor_manager.hpp"
#include "motor/stm32f405/drone_motor_config.hpp"
#include "null_esc_backend.hpp"
#include "silent_telemetry.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <task.h>

#include <act_ao/abs_active_object_handler.hpp>
#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace
{

using quadrille::attitude::Angles;
using quadrille::attitude::AttitudeData;
using quadrille::attitude::AttitudeEvent;
using quadrille::attitude::AttitudeManager;
using quadrille::attitude::AttitudeState;
using quadrille::attitude::RADIANS;
using quadrille::imu::CompassData;
using quadrille::imu::ImuData;
using quadrille::imu::ImuState;
using quadrille::imu::Vector3;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of imu: the highest below the thread of the timers */
constexpr UBaseType_t IMU_PRIORITY = configMAX_PRIORITIES - 2U;

/** @brief The size of the stack of the object of imu, in bytes, as in imu-board-check: the imu line
 *         logs what is left */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The priority of the object of attitude, the loop: below imu, whose deposits it takes */
constexpr UBaseType_t ATTITUDE_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the object of attitude, in bytes: the attitude is calculated and
 *         logged in it; the loop line logs what is left */
constexpr std::size_t ATTITUDE_STACK_BYTES = 4096;

/** @brief The turns of the loop between two lines of the attitude */
constexpr std::uint32_t ATTITUDE_EVERY = 100;

/** @brief The turns of the loop between two lines of the counts */
constexpr std::uint32_t COUNTS_EVERY = 1000;

/** @brief The listener of the attitude: keeps the last one, which the loop logs */
class LastAttitude final : public quadrille::attitude::AbsAttitudeListener
{
  public:
    void onAttitude(const AttitudeData &data) override
    {
        m_data = data;
    }

    /** @return The last attitude told */
    [[nodiscard]] const AttitudeData &data() const
    {
        return m_data;
    }

  private:
    AttitudeData m_data;
};

/**
 * @brief The listener of imu: passes each call on to the attitude, then keeps, for the loop to log,
 *        what only the thread of imu may read
 */
class CountingListener final : public quadrille::imu::AbsImuListener
{
  public:
    /**
     * @brief Constructor
     * @param attitude What each call is passed on to; must outlive the listener
     */
    explicit CountingListener(AttitudeManager &attitude)
        : m_attitude(attitude)
    {
    }

    /**
     * @brief Gives the manager of imu, for the samples it missed; set once, before it starts
     * @note A setter, not a parameter of the constructor: the manager is made with this listener,
     *       so the listener is made first, without it.
     */
    void setManager(const quadrille::imu::ImuManager &manager)
    {
        m_manager = &manager;
    }

    void onImuData(const ImuData &data) override
    {
        // First, so that the deposit is not delayed.
        m_attitude.onImuData(data);
        if (m_manager != nullptr)
        {
            m_missedSamples.store(m_manager->missedSamples(), std::memory_order_relaxed);
        }
        // A change of state has no values either, and is not a sample.
        const bool isChange = data.state != m_state;
        m_state = data.state;
        if (!isChange && data.state == ImuState::MEASURING &&
            !data.measures.angularRate.has_value())
        {
            m_samplesWithoutValues.fetch_add(1, std::memory_order_relaxed);
        }
        if (m_task.load(std::memory_order_relaxed) == nullptr)
        {
            m_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_relaxed);
        }
    }

    void onCompassData(const CompassData &data) override
    {
        m_attitude.onCompassData(data);
    }

    /** @return The samples imu missed since the start */
    [[nodiscard]] std::uint32_t missedSamples() const
    {
        return m_missedSamples.load(std::memory_order_relaxed);
    }

    /** @return The samples without values since the start */
    [[nodiscard]] std::uint32_t samplesWithoutValues() const
    {
        return m_samplesWithoutValues.load(std::memory_order_relaxed);
    }

    /**
     * @brief Get the stack left free in the thread of imu
     * @note Scans that stack, which takes longer than a turn: for the loop, once its turn is timed;
     *       in the thread of imu, it would delay the turn.
     * @return The words left free; 0 before the first call of imu
     */
    [[nodiscard]] std::uint32_t stackFree() const
    {
        auto *const task = m_task.load(std::memory_order_relaxed);
        return task == nullptr ? 0U : static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
    }

  private:
    AttitudeManager &m_attitude;
    const quadrille::imu::ImuManager *m_manager{nullptr};
    ImuState m_state{ImuState::STARTING}; ///< Of the last call; of the thread of imu only
    std::atomic<std::uint32_t> m_missedSamples{0};
    std::atomic<std::uint32_t> m_samplesWithoutValues{0};
    std::atomic<TaskHandle_t> m_task{nullptr}; ///< The thread of imu, from its first call on
};

/**
 * @brief The handler of the object of attitude: passes each call on to the attitude, and times each
 *        turn; then logs, out of the time measured
 */
class TimedLoop final : public act::ao::AbsActiveObjectHandler<AttitudeEvent>
{
  public:
    /**
     * @brief Constructor
     * @param clock The clock the turns are timed on, that of the samples; must outlive the loop
     * @param diag The logs; must outlive the loop
     * @param attitude What each call is passed on to; must outlive the loop
     * @param last The attitude it tells; must outlive the loop
     * @param imu What the thread of imu keeps for the counts; must outlive the loop
     */
    TimedLoop(const act::timer::AbsTimerManager &clock,
              quadrille::diag::DiagManager &diag,
              AttitudeManager &attitude,
              const LastAttitude &last,
              const CountingListener &imu)
        : m_clock(clock),
          m_logger(diag.rootLogger().createSubLogger("attitude-check")),
          m_attitude(attitude),
          m_last(last),
          m_imu(imu)
    {
    }

    void onStart() override
    {
        m_attitude.onStart();
    }

    void handle(const AttitudeEvent &event) override
    {
        const act::os::Clock::time_point start = m_clock.now();
        m_attitude.handle(event);
        const act::os::Clock::time_point end = m_clock.now();
        m_longestTurn = std::max(m_longestTurn, end - start);
        keepDelay(end);
        ++m_turns;
        if (m_turns % ATTITUDE_EVERY == 0)
        {
            logAttitude();
        }
        if (m_turns % COUNTS_EVERY == 0)
        {
            logCounts();
        }
    }

  private:
    /** @brief Keep the delay of a turn that told an attitude at a sample, ended at a time */
    void keepDelay(act::os::Clock::time_point end)
    {
        const AttitudeData &data = m_last.data();
        if (data.time != m_lastTime && data.state == AttitudeState::READY)
        {
            m_longestDelay = std::max(m_longestDelay, end - data.time);
        }
        m_lastTime = data.time;
    }

    void logAttitude()
    {
        const AttitudeData &data = m_last.data();
        auto line = m_logger.info();
        line << "attitude: " << quadrille::attitude::attitudeStateName(data.state);
        if (data.orientation.has_value())
        {
            const Angles angles = quadrille::attitude::anglesOf(*data.orientation);
            line << " roll " << angles.roll << " pitch " << angles.pitch << " heading "
                 << angles.heading << ' ' << quadrille::attitude::headingStateName(data.heading);
        }
    }

    /** @brief Log the counts since the last such lines, and start them again */
    void logCounts()
    {
        const std::uint32_t missed = m_imu.missedSamples();
        const std::uint32_t withoutValues = m_imu.samplesWithoutValues();
        m_logger.info() << "imu: " << missed - m_missedAtLastLine << " samples missed, "
                        << withoutValues - m_withoutValuesAtLastLine << " without values; "
                        << m_imu.stackFree() << " words of stack free";
        const std::uint32_t overwritten = m_attitude.overwrittenSamples();
        const std::uint32_t withoutSample = m_attitude.turnsWithoutSample();
        m_logger.info() << "loop: " << overwritten - m_overwrittenAtLastLine << " written over, "
                        << withoutSample - m_withoutSampleAtLastLine
                        << " turns without sample; longest turn " << m_longestTurn.count()
                        << " us, delay " << m_longestDelay.count() << " us; "
                        << static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr))
                        << " words of stack free";
        const Vector3 offset = m_attitude.learntOffset();
        m_logger.info() << "attitude: learnt offset (" << offset.x / RADIANS << ", "
                        << offset.y / RADIANS << ", " << offset.z / RADIANS << ") deg/s";
        m_missedAtLastLine = missed;
        m_withoutValuesAtLastLine = withoutValues;
        m_overwrittenAtLastLine = overwritten;
        m_withoutSampleAtLastLine = withoutSample;
        m_longestTurn = {};
        m_longestDelay = {};
    }

    const act::timer::AbsTimerManager &m_clock;
    quadrille::diag::Logger m_logger;
    AttitudeManager &m_attitude;
    const LastAttitude &m_last;
    const CountingListener &m_imu;
    act::os::Clock::time_point m_lastTime;     ///< Of the attitude, at the last turn
    act::os::Clock::duration m_longestTurn{};  ///< Since the last counts lines
    act::os::Clock::duration m_longestDelay{}; ///< Since the last counts lines
    std::uint32_t m_turns{0};
    std::uint32_t m_missedAtLastLine{0};
    std::uint32_t m_withoutValuesAtLastLine{0};
    std::uint32_t m_overwrittenAtLastLine{0};
    std::uint32_t m_withoutSampleAtLastLine{0};
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by main(). esc, motor, attitude and imu are made before the init() of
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
act::ao::ActiveObject<AttitudeEvent, AttitudeManager::QUEUE_CAPACITY> attitudeEvents;
act::os::ThreadStack<ATTITUDE_STACK_BYTES> attitudeStack;
LastAttitude lastAttitude;
/** @brief imu and attitude are given their node; nothing is sent */
quadrille::telemetry::SilentTelemetry silentTelemetry{diagManager};
/** @brief Takes the commands of motor, and sends them nowhere */
quadrille::esc::NullEscBackend escBackend;
quadrille::esc::EscManager escManager{diagManager, escBackend};
quadrille::motor::MotorManager motorManager{
    diagManager, escManager, quadrille::motor::DRONE_MOTOR_CONFIG};
quadrille::attitude::ComplementaryFilter filter;
AttitudeManager attitudeManager{clocks,
                                diagManager,
                                silentTelemetry.root(),
                                motorManager,
                                filter,
                                attitudeEvents,
                                lastAttitude};
CountingListener listener{attitudeManager};
TimedLoop timedLoop{timers, diagManager, attitudeManager, lastAttitude, listener};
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
    // (CPP-21). Then the objects, that of attitude before that of imu, whose calls wake it, the
    // timers, and the scheduler last: a static active object is started before the scheduler, which
    // leaves the interrupts masked until then. The counter of the time first, which the timers
    // would start only later: the logs read it from the first one.
    timeCounter.start();
    if (!diagManager.init())
    {
        halt();
    }
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    // The bus is set up before imu uses it (CPP-21).
    if (bus.init() != quadrille::i2c::I2c1Bus::InitResult::OK)
    {
        logger.error() << "attitude-board-check: the clock of APB1 does not allow the I2C fast "
                          "mode";
        halt();
    }
    if (!escManager.init())
    {
        logger.error() << "attitude-board-check: esc did not start";
        halt();
    }
    if (!motorManager.init())
    {
        logger.error() << "attitude-board-check: motor did not start";
        halt();
    }
    if (!attitudeManager.init())
    {
        logger.error() << "attitude-board-check: attitude did not start";
        halt();
    }
    listener.setManager(imuManager);
    if (!imuManager.init())
    {
        logger.error() << "attitude-board-check: imu did not start";
        halt();
    }
    attitudeEvents.start(
        timedLoop,
        {.name = "attitude", .priority = ATTITUDE_PRIORITY, .stack = attitudeStack});
    imuEvents.start(imuManager, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    logger.info() << "attitude-board-check started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
