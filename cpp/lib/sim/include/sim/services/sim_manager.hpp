#pragma once

#include "imu/services/abs_imu_backend.hpp"
#include "sim/models/sim_config.hpp"
#include "sim/services/abs_step_queue.hpp"
#include "sim/services/sim_baro_backend.hpp"
#include "sim/services/sim_esc_backend.hpp"
#include "sim/services/sim_imu_backend.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer.hpp>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/transport/Node.hh>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace quadrille::baro
{
class AbsBaroBackend;
} // namespace quadrille::baro

namespace quadrille::esc
{
class AbsEscBackend;
} // namespace quadrille::esc

namespace quadrille::sim
{

/**
 * @brief What exists on the simulation platform only (docs/architecture/logical-components.md):
 *        today, the time played by Gazebo, and the sensors and the motors of a drone
 * @note Reads the topics of Gazebo with gz-transport, whose one thread runs the step of the
 *       simulation, a message at a time: the logical timers are moved to the time of the message,
 *       its measure is given to its backend, then the queues of the program are emptied. Everything
 *       a step calls runs in that thread.
 */
class SimManager : public act::foundation::AbsManager
{
  public:
    /**
     * @brief Constructor
     * @param config What is read from Gazebo and sent to it: by default, its clock only
     */
    explicit SimManager(SimConfig config = {});

    /** @brief Stops reading Gazebo before the logical timers are destroyed */
    ~SimManager() override = default;

  public:
    /**
     * @brief Subscribe to the topics of Gazebo, and wait for its first time
     * @note It does not wait for the sensors, which a paused Gazebo does not send: silentTopics()
     *       says which one gives nothing.
     * @return true once the logical clock has the time of Gazebo, false otherwise
     */
    bool init() override;

    /**
     * @brief The timers of the logical clock: the time of Gazebo
     * @return The manager, which lives as long as this one; its timers are destroyed before it
     */
    [[nodiscard]] act::timer::AbsTimerManager &logicalTimers();

    /** @return The backend of the IMU and of the compass, which lives as long as this one */
    [[nodiscard]] imu::AbsImuBackend &imuBackend();

    /** @return The backend of the barometer, which lives as long as this one */
    [[nodiscard]] baro::AbsBaroBackend &baroBackend();

    /**
     * @brief Get the backend of the ESC, which turns the rotors of the drone
     * @note Its send() is called from a step only.
     * @return The backend, which lives as long as this one
     */
    [[nodiscard]] esc::AbsEscBackend &escBackend();

    /**
     * @brief Start the steps: from now on, each message gives its measure to its backend, then
     *        empties the queues
     * @note Called once, when the init() of each manager succeeded and each queue has its handler.
     *       Before it, the time moves on and no measure is given.
     * @param queues The queues, emptied in this order, and again until none has a message; each
     * must live until stop() returns
     */
    void startSteps(std::initializer_list<std::reference_wrapper<AbsStepQueue>> queues);

    /**
     * @brief Get how many samples of the IMU never came, or came too late to be given, since the
     *        steps started: gz-transport drops messages in silence when the drone is too slow
     * @note From any thread. The samples dropped after a reset of the world, whose times go back,
     *       are not counted.
     * @return The samples missing in the times of those given
     */
    [[nodiscard]] std::uint32_t missingSamples() const;

    /**
     * @brief Get the sensors that gave nothing SENSOR_SILENCE after the first time of Gazebo: the
     *        drone is not in the world, or its topic was never found
     * @note Never from a step, as stop().
     * @return Their topics; empty before that time, which stands still while Gazebo is paused
     */
    [[nodiscard]] std::vector<std::string> silentTopics() const;

    /**
     * @brief Take nothing more from Gazebo, and stop the rotors if a command was sent; returns
     *        once a step that runs is done
     * @note The program calls it first when it stops, so nothing of a step is called while the
     *       components are stopped and destroyed.
     * @warning Never from a step, a call of a timer of logicalTimers() included: the mutex it takes
     *          is held during a step, so it would block for ever.
     */
    void stop();

  private:
    /** @brief A sensor to read */
    struct Sensor
    {
        std::string topic;    ///< Empty when it is not read
        bool hasGiven{false}; ///< Whether a message came
    };

    /** @brief The step of a message of the clock */
    void onClock(const gz::msgs::Clock &clock);

    /** @brief The step of a sample of the IMU */
    void onImu(const gz::msgs::IMU &sample);

    /** @brief The step of a field of the compass */
    void onCompass(const gz::msgs::Magnetometer &field);

    /** @brief The step of a pressure */
    void onBarometer(const gz::msgs::FluidPressure &pressure);

    /**
     * @brief Move the logical timers to the time of a message: the first one sets theirs, a later
     *        one moves it on, with a call at each deadline in the way
     * @note The mutex is held.
     * @param time The time of the message
     * @return Whether the message is to be taken: not after stop(), nor when its time is before the
     *         logical clock, which never goes back
     */
    [[nodiscard]] bool takeTime(act::os::Clock::time_point time);

    /** @brief Take a message of a sensor: its time, then that the sensor gives something
     *  @return Whether its measure is to be given: the message is taken, and the steps started */
    [[nodiscard]] bool takeMeasure(act::os::Clock::time_point time, Sensor &sensor);

    /** @brief Count the samples missing between the last one given and one at a time */
    void countMissing(act::os::Clock::time_point time);

    /** @brief Empty the queues, in their order, until none has a message; the mutex is held */
    void emptyQueues();

    /** @brief From the call of the timer, in a step: note the sensors that gave nothing */
    void noteSilentSensors();

  private:
    SimConfig m_config;
    act::timer::ManualTimerManager m_logicalTimers;
    SimImuBackend m_imuBackend;
    SimBaroBackend m_baroBackend;
    SimEscBackend m_escBackend{m_logicalTimers}; ///< Its timer is one of the logical clock

    /** @brief Held during a step: the steps never overlap, and stop() waits for the one that runs
     */
    mutable std::mutex m_mutex;
    /** @brief Told when the first time of Gazebo is taken, which init() waits for */
    std::condition_variable m_firstTime;
    bool m_hasTime{false};
    bool m_stopped{false};
    bool m_areStepsStarted{false};
    bool m_isFirstMeasureTaken{false}; ///< Whether a measure came since the steps started
    std::vector<std::reference_wrapper<AbsStepQueue>> m_queues;
    Sensor m_imu;
    Sensor m_compass;
    Sensor m_barometer;
    std::vector<std::string> m_silentTopics;
    /** @brief The time of the last sample given; none before the first */
    std::optional<act::os::Clock::time_point> m_lastSample;
    std::atomic<std::uint32_t> m_missingSamples{0};
    act::timer::Timer m_silence; ///< SENSOR_SILENCE, on the logical clock
    // Last: destroyed first, so no new message reaches the rest once it is gone; made by init(),
    // where what it throws is caught.
    std::optional<gz::transport::Node> m_node;
};

} // namespace quadrille::sim
