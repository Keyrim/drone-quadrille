#pragma once

#include "imu/services/abs_imu_backend.hpp"
#include "sim/models/sim_config.hpp"
#include "sim/models/sticks.hpp"
#include "sim/services/abs_step_queue.hpp"
#include "sim/services/sim_baro_backend.hpp"
#include "sim/services/sim_esc_backend.hpp"
#include "sim/services/sim_imu_backend.hpp"
#include "sim/types/link_state.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace quadrille::baro
{
class AbsBaroBackend;
} // namespace quadrille::baro

namespace quadrille::esc
{
class AbsEscBackend;
} // namespace quadrille::esc

namespace quadrille::telemetry
{
class TelemetryNode;
} // namespace quadrille::telemetry

namespace quadrille::sim
{

class ExactStateTelemetry;
class StepChannel;
struct StepFrame;

/**
 * @brief What exists on the simulation platform only (docs/architecture/logical-components.md):
 *        today, the time played by Gazebo, and the sensors and the motors of a drone
 * @note Gazebo sends a frame per step of its physics, and waits for its answer. A thread of
 *       SimManager runs the step of each frame: the logical timers are moved to its time, its
 *       measures are given to their backends, the queues of the program are emptied, then the
 *       answer leaves, with the speeds of the rotors when there are some. Everything a step calls
 *       runs in that thread.
 */
class SimManager : public act::foundation::AbsManager
{
  public:
    /**
     * @brief Constructor
     * @param config The drone of Gazebo to join, and how
     */
    explicit SimManager(SimConfig config);

    /** @brief See stop() */
    ~SimManager() override;

  public:
    /**
     * @brief Join the drone of Gazebo, looked for until the timeout of the configuration, take its
     *        time, and start to answer its steps
     * @note Called once. A paused Gazebo welcomes a drone too.
     * @return true once Gazebo waits for the drone, the logical clock at its time; false otherwise,
     *         linkState() then says why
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
     * @note Its send() is called in a step, or in a queue emptied while no frame comes: the
     *       command then leaves with the next answer.
     * @return The backend, which lives as long as this one
     */
    [[nodiscard]] esc::AbsEscBackend &escBackend();

    /**
     * @brief Set the sticks of the pilot, which Gazebo shows: they leave with each answer until the
     *        next ones; NO_RADIO before the first ones
     * @note Called in a step, or in a queue emptied while no frame comes, as the send() of
     *       escBackend().
     * @param sticks The sticks
     */
    void setSticks(const Sticks &sticks);

    /**
     * @brief Make the groups of the exact state of the drone, under the node `sim`: once the steps
     *        are started, each one publishes that of its frame, at the time of its sample of the
     *        IMU
     * @note Called once at most, after init(), and before the first configuration of telemetry is
     *       applied. Without it, the exact state is not used.
     * @param parent The node of telemetry that `sim` is made under; its tree must live until stop()
     *        returns, which removes the groups
     */
    void startTelemetry(telemetry::TelemetryNode &parent);

    /**
     * @brief Start the steps: from now on, each frame gives its measures to their backends, then
     *        empties the queues; they are emptied too while no frame comes, each IDLE_PERIOD
     * @note Called once, when the init() of each manager succeeded and each queue has its handler.
     *       Before it, the time moves on, no measure is given, and each frame is answered.
     * @param queues The queues, emptied in this order, and again until none has a message; each
     *        must live until stop() returns
     */
    void startSteps(std::initializer_list<std::reference_wrapper<AbsStepQueue>> queues);

    /**
     * @brief Get how many samples of the IMU never came, or came too late to be given, since the
     *        steps started: Gazebo sends no frame for a step that it could not measure
     * @note From any thread.
     * @return The samples missing in the times of those given
     */
    [[nodiscard]] std::uint32_t missingSamples() const;

    /**
     * @brief Get where the link with Gazebo is; once it is not JOINED any more, no step runs
     * @note From any thread.
     * @return The state: why init() failed, or why the link ended; NOT_JOINED before init(), and
     *         after a stop() that ended the link itself
     */
    [[nodiscard]] LinkState linkState() const;

    /**
     * @brief Get how long Gazebo waited for the answer before the last frame
     * @note From any thread; in a step, the last frame is the one of the step.
     * @return The wait, in ns of real time; 0 before the second frame
     */
    [[nodiscard]] std::int64_t lastWaitNs() const;

    /**
     * @brief Take nothing more from Gazebo, once a step that runs is done and answered, then
     *        remove the groups of startTelemetry() and end the link: Gazebo stops the rotors that
     *        the drone turned, and goes on without it
     * @note The program calls it before it stops and destroys the components, so nothing of a step
     *       is called meanwhile. Safe without init(), and more than once.
     * @warning After startTelemetry(), the thread of telemetry must have ended: it reads the groups
     *          with no lock.
     * @warning Never from a step, a call of a timer of logicalTimers() included: it would wait for
     *          itself for ever.
     */
    void stop();

  private:
    /**
     * @brief Look for Gazebo once, and ask to join the drone
     * @return JOINED, m_channel made and the logical clock at the time of Gazebo; or why not
     */
    [[nodiscard]] LinkState join();

    /** @brief The thread of the steps, until stop() or the end of the link */
    void run();

    /**
     * @brief Wait for the next frame, and do what it asks; empty the queues when none comes for
     *        IDLE_PERIOD
     * @return JOINED, or why the link ended
     */
    [[nodiscard]] LinkState takeNext();

    /**
     * @brief Run the step of a frame, and answer it; or take the end of the link
     * @param frame The frame
     * @return JOINED, or why the link ended
     */
    [[nodiscard]] LinkState takeFrame(const StepFrame &frame);

    /**
     * @brief Move the logical timers to the time of a frame, with a call at each deadline in the
     *        way, then, once the steps are started, give its measures and empty the queues; nothing
     *        when its time is before the logical clock, which never goes back
     * @note The mutex is held.
     * @param frame The frame of the step
     */
    void runStep(const StepFrame &frame);

    /** @brief Count the samples missing between the last one given and one at a time */
    void countMissing(act::os::Clock::time_point time);

    /** @brief Empty the queues, in their order, until none has a message; the mutex is held */
    void emptyQueues();

  private:
    const SimConfig m_config;
    act::timer::ManualTimerManager m_logicalTimers;
    SimImuBackend m_imuBackend;
    SimBaroBackend m_baroBackend;
    SimEscBackend m_escBackend{m_logicalTimers}; ///< Its timer is one of the logical clock

    /** @brief Held during a step, and by startTelemetry() and startSteps(), which another thread
     *         calls */
    std::mutex m_mutex;
    std::unique_ptr<ExactStateTelemetry> m_exactState; ///< Null without telemetry
    std::vector<std::reference_wrapper<AbsStepQueue>> m_queues;
    Sticks m_sticks; ///< Of the next answers
    bool m_areStepsStarted{false};
    bool m_isFirstMeasureTaken{false}; ///< Whether a measure came since the steps started
    /** @brief The time of the last sample given; none before the first */
    std::optional<act::os::Clock::time_point> m_lastSample;

    std::atomic<std::uint32_t> m_missingSamples{0};
    std::atomic<std::int64_t> m_lastWaitNs{0};
    std::atomic<LinkState> m_linkState{LinkState::NOT_JOINED};
    std::atomic<bool> m_isStopping{false}; ///< Asks the thread to end

    std::unique_ptr<StepChannel> m_channel; ///< Of the thread, while it runs; null without a link
    std::thread m_thread;                   ///< Of the steps, from init() to stop()
};

} // namespace quadrille::sim
