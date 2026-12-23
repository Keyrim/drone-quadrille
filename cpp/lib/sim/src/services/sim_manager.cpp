#include "sim/services/sim_manager.hpp"

#include "baro/services/abs_baro_backend.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "sim/constants/sim_timings.hpp"
#include "sim/models/sim_config.hpp"
#include "sim/services/abs_step_queue.hpp"
#include "sim/utilities/time_of.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/transport/Node.hh>

#include <atomic>
#include <cstdint>
#include <exception>
#include <functional>
#include <initializer_list>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace quadrille::sim
{

namespace
{

    /** @brief The microtesla in a tesla */
    constexpr double MICROTESLAS = 1e6;

    /** @brief A vector of Gazebo, times a scale, in floats */
    imu::Vector3 toVector3(const gz::msgs::Vector3d &vector, double scale = 1.0)
    {
        return {.x = static_cast<float>(vector.x() * scale),
                .y = static_cast<float>(vector.y() * scale),
                .z = static_cast<float>(vector.z() * scale)};
    }

} // namespace

SimManager::SimManager(SimConfig config)
    : m_config(std::move(config)),
      m_imu{.topic = m_config.sensors.imu},
      m_compass{.topic = m_config.sensors.compass},
      m_barometer{.topic = m_config.sensors.barometer},
      m_silence(m_logicalTimers,
                [this](act::timer::Timer::StartId /*start*/) { noteSilentSensors(); })
{
}

bool SimManager::init()
{
    // gz-transport may throw, from the making of the node on (CPP-5): turned into a failure.
    try
    {
        m_node.emplace();
        // Before the subscriptions: no step runs yet.
        if (!m_config.motors.topic.empty())
        {
            const gz::transport::Node::Publisher motors =
                m_node->Advertise<gz::msgs::Actuators>(m_config.motors.topic);
            if (!motors)
            {
                return false;
            }
            m_escBackend.setOutput(motors, m_config.motors.maxSpeed);
        }
        const bool isSubscribed =
            m_node->Subscribe(m_config.clockTopic, &SimManager::onClock, this) &&
            (m_imu.topic.empty() || m_node->Subscribe(m_imu.topic, &SimManager::onImu, this)) &&
            (m_compass.topic.empty() ||
             m_node->Subscribe(m_compass.topic, &SimManager::onCompass, this)) &&
            (m_barometer.topic.empty() ||
             m_node->Subscribe(m_barometer.topic, &SimManager::onBarometer, this));
        if (!isSubscribed)
        {
            return false;
        }
    }
    catch (const std::exception &)
    {
        return false;
    }
    // The logical clock is known before anything is armed on it.
    std::unique_lock guard{m_mutex};
    return m_firstTime.wait_for(guard, m_config.firstClockTimeout, [this] { return m_hasTime; });
}

act::timer::AbsTimerManager &SimManager::logicalTimers()
{
    return m_logicalTimers;
}

imu::AbsImuBackend &SimManager::imuBackend()
{
    return m_imuBackend;
}

baro::AbsBaroBackend &SimManager::baroBackend()
{
    return m_baroBackend;
}

esc::AbsEscBackend &SimManager::escBackend()
{
    return m_escBackend;
}

void SimManager::startSteps(std::initializer_list<std::reference_wrapper<AbsStepQueue>> queues)
{
    const std::scoped_lock guard{m_mutex};
    m_queues = queues;
    m_areStepsStarted = true;
}

std::uint32_t SimManager::missingSamples() const
{
    return m_missingSamples.load(std::memory_order_relaxed);
}

std::vector<std::string> SimManager::silentTopics() const
{
    const std::scoped_lock guard{m_mutex};
    return m_silentTopics;
}

void SimManager::stop()
{
    const std::scoped_lock guard{m_mutex};
    m_stopped = true;
    m_escBackend.stop();
}

void SimManager::onClock(const gz::msgs::Clock &clock)
{
    const std::scoped_lock guard{m_mutex};
    if (takeTime(timeOf(clock.sim())))
    {
        emptyQueues();
    }
}

void SimManager::onImu(const gz::msgs::IMU &sample)
{
    const act::os::Clock::time_point time = timeOf(sample.header().stamp());
    const std::scoped_lock guard{m_mutex};
    if (takeMeasure(time, m_imu))
    {
        countMissing(time);
        m_imuBackend.giveSample({.angularRate = toVector3(sample.angular_velocity()),
                                 .acceleration = toVector3(sample.linear_acceleration())});
        emptyQueues();
    }
}

void SimManager::onCompass(const gz::msgs::Magnetometer &field)
{
    const std::scoped_lock guard{m_mutex};
    if (takeMeasure(timeOf(field.header().stamp()), m_compass))
    {
        m_imuBackend.giveField(toVector3(field.field_tesla(), MICROTESLAS));
        emptyQueues();
    }
}

void SimManager::onBarometer(const gz::msgs::FluidPressure &pressure)
{
    const std::scoped_lock guard{m_mutex};
    if (takeMeasure(timeOf(pressure.header().stamp()), m_barometer))
    {
        m_baroBackend.givePressure(static_cast<float>(pressure.pressure()));
        emptyQueues();
    }
}

bool SimManager::takeTime(act::os::Clock::time_point time)
{
    if (m_stopped)
    {
        return false;
    }
    if (!m_hasTime)
    {
        m_logicalTimers.setNow(time);
        m_silence.startOnce(SENSOR_SILENCE);
        m_hasTime = true;
        m_firstTime.notify_all();
        return true;
    }
    if (time < m_logicalTimers.now())
    {
        return false;
    }
    if (time > m_logicalTimers.now())
    {
        // The calls of the timers run here, with the lock held.
        m_logicalTimers.advance(time - m_logicalTimers.now());
    }
    return true;
}

bool SimManager::takeMeasure(act::os::Clock::time_point time, Sensor &sensor)
{
    if (!takeTime(time))
    {
        return false;
    }
    sensor.hasGiven = true;
    if (m_areStepsStarted && !m_isFirstMeasureTaken)
    {
        // The managers start before their first measure, which they would miss otherwise: what
        // their init() posted is handled first.
        m_isFirstMeasureTaken = true;
        emptyQueues();
    }
    return m_areStepsStarted;
}

void SimManager::countMissing(act::os::Clock::time_point time)
{
    if (m_lastSample.has_value() && time > *m_lastSample)
    {
        // To the nearest: a step of the physics is not always a whole number of microseconds.
        const auto periods = (time - *m_lastSample + (IMU_PERIOD / 2)) / IMU_PERIOD;
        if (periods > 1)
        {
            m_missingSamples.fetch_add(static_cast<std::uint32_t>(periods - 1),
                                       std::memory_order_relaxed);
        }
    }
    m_lastSample = time;
}

void SimManager::emptyQueues()
{
    bool hasHandled = true;
    while (hasHandled)
    {
        hasHandled = false;
        for (AbsStepQueue &queue : m_queues)
        {
            hasHandled = queue.runUntilIdle() || hasHandled;
        }
    }
}

void SimManager::noteSilentSensors()
{
    // In a step, so with the mutex held: the logical timers move there only.
    for (const Sensor *sensor : {&m_imu, &m_compass, &m_barometer})
    {
        if (!sensor->topic.empty() && !sensor->hasGiven)
        {
            m_silentTopics.push_back(sensor->topic);
        }
    }
}

} // namespace quadrille::sim
