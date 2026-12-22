// attitude-board-check: the attitude of the drone, from the GY-86 of the flight controller board,
// watched on RTT. It logs, every 100 samples of the IMU, the state of the attitude, the roll, the
// pitch, the heading and what the heading follows; and, every 1000, the samples missed and without
// values, the longest call of attitude-estimation, the stack left, then the offset of the gyroscope
// it learnt. Turn the board by hand to see the angles follow.

#include "attitude_estimation/constants/filter_settings.hpp"
#include "attitude_estimation/models/angles.hpp"
#include "attitude_estimation/models/attitude_data.hpp"
#include "attitude_estimation/services/abs_attitude_listener.hpp"
#include "attitude_estimation/services/attitude_manager.hpp"
#include "attitude_estimation/types/attitude_state.hpp"
#include "attitude_estimation/types/heading_state.hpp"
#include "attitude_estimation/utilities/angles_of.hpp"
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
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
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

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace
{

using quadrille::attitude_estimation::Angles;
using quadrille::attitude_estimation::AttitudeData;
using quadrille::attitude_estimation::AttitudeManager;
using quadrille::attitude_estimation::RADIANS;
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

/** @brief The size of the stack of the object of imu, in bytes, as in imu-board-check: the attitude
 *         is calculated and logged in it; the counts line logs what is left */
constexpr std::size_t IMU_STACK_BYTES = 4096;

/** @brief The samples between two lines of the attitude */
constexpr std::uint32_t ATTITUDE_EVERY = 100;

/** @brief The samples between two lines of the counts */
constexpr std::uint32_t COUNTS_EVERY = 1000;

/** @brief The listener of the attitude: keeps the last one, which the listener of imu logs */
class LastAttitude final : public quadrille::attitude_estimation::AbsAttitudeListener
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
 * @brief The listener of imu: passes each call on to the attitude, and times it; then logs, out of
 *        the time measured
 */
class TimedListener final : public quadrille::imu::AbsImuListener
{
  public:
    /**
     * @brief Constructor
     * @param clock The clock the calls are timed on; must outlive the listener
     * @param diag The logs; must outlive the listener
     * @param attitude What each call is passed on to; must outlive the listener
     * @param last The attitude it tells; must outlive the listener
     */
    TimedListener(const act::timer::AbsTimerManager &clock,
                  quadrille::diag::DiagManager &diag,
                  AttitudeManager &attitude,
                  const LastAttitude &last)
        : m_clock(clock),
          m_logger(diag.rootLogger().createSubLogger("attitude-check")),
          m_attitude(attitude),
          m_last(last)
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
        const act::os::Clock::time_point start = m_clock.now();
        m_attitude.onImuData(data);
        keepLongest(m_clock.now() - start);
        ++m_samples;
        if (data.state == ImuState::MEASURING && !data.measures.angularRate.has_value())
        {
            ++m_withoutValues;
        }
        if (m_samples % ATTITUDE_EVERY == 0)
        {
            logAttitude();
        }
        if (m_samples % COUNTS_EVERY == 0)
        {
            logCounts();
        }
    }

    void onCompassData(const CompassData &data) override
    {
        const act::os::Clock::time_point start = m_clock.now();
        m_attitude.onCompassData(data);
        keepLongest(m_clock.now() - start);
    }

  private:
    void keepLongest(act::os::Clock::duration call)
    {
        m_longest = std::max(m_longest, call);
    }

    void logAttitude()
    {
        const AttitudeData &data = m_last.data();
        auto line = m_logger.info();
        line << "attitude: " << quadrille::attitude_estimation::attitudeStateName(data.state);
        if (data.orientation.has_value())
        {
            const Angles angles = quadrille::attitude_estimation::anglesOf(*data.orientation);
            line << " roll " << angles.roll << " pitch " << angles.pitch << " heading "
                 << angles.heading << ' '
                 << quadrille::attitude_estimation::headingStateName(data.heading);
        }
    }

    /** @brief Log the counts since the last such line, and start them again */
    void logCounts()
    {
        const std::uint32_t missed = m_manager != nullptr ? m_manager->missedSamples() : 0U;
        m_logger.info() << "imu: " << missed - m_missedAtLastLine << " samples missed, "
                        << m_withoutValues << " without values; the longest call "
                        << m_longest.count() << " us; "
                        << static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr))
                        << " words of stack free";
        const Vector3 offset = m_attitude.learntOffset();
        m_logger.info() << "attitude: learnt offset (" << offset.x / RADIANS << ", "
                        << offset.y / RADIANS << ", " << offset.z / RADIANS << ") deg/s";
        m_missedAtLastLine = missed;
        m_withoutValues = 0;
        m_longest = {};
    }

    const act::timer::AbsTimerManager &m_clock;
    quadrille::diag::Logger m_logger;
    AttitudeManager &m_attitude;
    const LastAttitude &m_last;
    const quadrille::imu::ImuManager *m_manager{nullptr};
    act::os::Clock::duration m_longest{}; ///< The longest call since the last counts line
    std::uint32_t m_samples{0};
    std::uint32_t m_withoutValues{0};
    std::uint32_t m_missedAtLastLine{0};
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by main(). The attitude and imu are made before the init() of diagManager:
// their constructors only create loggers and timers, which do not need it started.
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
LastAttitude lastAttitude;
AttitudeManager attitudeManager{diagManager, lastAttitude};
TimedListener listener{timers, diagManager, attitudeManager, lastAttitude};
quadrille::imu::ImuManager imuManager{
    clocks, diagManager, imuEvents, backend, listener, quadrille::imu::DRONE_IMU_CONFIG};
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
        logger.error() << "attitude-board-check: the clock of APB1 does not allow the I2C fast "
                          "mode";
        halt();
    }
    if (!attitudeManager.init())
    {
        logger.error() << "attitude-board-check: attitude-estimation did not start";
        halt();
    }
    listener.setManager(imuManager);
    if (!imuManager.init())
    {
        logger.error() << "attitude-board-check: imu did not start";
        halt();
    }
    imuEvents.start(imuManager, {.name = "imu", .priority = IMU_PRIORITY, .stack = imuStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    logger.info() << "attitude-board-check started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
