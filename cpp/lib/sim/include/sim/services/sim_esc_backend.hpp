#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"

#include <act_timer/timer.hpp>
#include <gz/transport/Node.hh>

#include <atomic>
#include <cstdint>
#include <optional>

namespace act::timer
{
class AbsTimerManager;
} // namespace act::timer

namespace quadrille::sim
{

/**
 * @brief The ESC of a simulated drone: the four commands, sent to Gazebo as speeds of its rotors
 * @note Each command is sent once, and Gazebo holds the last speeds for ever. So the hold is a
 *       timer of the logical clock, started again at each command, whose end sends four stops.
 *       While Gazebo is paused, the hold stands still too.
 * @note It has no lock of its own: send(), the end of the hold and stop() must not overlap, so each
 *       is called with the mutex of the step held, and none of them takes it.
 */
class SimEscBackend final : public esc::AbsEscBackend
{
  public:
    /**
     * @brief Constructor
     * @param timers The timers of the logical clock; must outlive the backend
     */
    explicit SimEscBackend(act::timer::AbsTimerManager &timers);

    /**
     * @brief Give what the speeds are sent on
     * @note Never while a step runs: it has no lock against send() and the end of the hold.
     * @param publisher Of the topic of the motors, a gz::msgs::Actuators
     * @param maxSpeed The speed of a rotor at the command 1, in rad/s; above 0 and finite, else
     *        start() fails
     */
    void setOutput(const gz::transport::Node::Publisher &publisher, double maxSpeed);

    /**
     * @brief Send four stops if a command was ever sent, then nothing any more
     * @note With the mutex of the step held. It waits for no timer. That these stops did not leave
     *       is not told: no send() comes after them.
     */
    void stop();

  public:
    /**
     * @brief Accept the commands from now on; nothing is sent before the first one, as Gazebo
     *        starts with its rotors at rest
     * @note Before the first step that sends.
     * @return OK; NO_OUTPUT without setOutput(), or with a highest speed not above 0 or not finite;
     *         BUSY when it was started, or stopped, already
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Send the speeds of the commands, and start the hold again
     * @note From a step only.
     * @param commands One command per motor, each from 0 to 1
     * @return OK; FAILED when the speeds did not leave, the hold then going on as it was; when the
     *         stops of the last hold did not leave; or when it is not started, or stopped
     */
    [[nodiscard]] SendResult send(const esc::EscCommands &commands) override;

    /**
     * @brief Tells how many times the hold ended with no new command
     * @note From any thread.
     * @return The count since start()
     */
    [[nodiscard]] std::uint32_t silences() const override;

  private:
    /** @brief What it does with a command */
    enum class State : std::uint8_t
    {
        IDLE,    ///< Refused: not started yet
        STARTED, ///< Sent; none was so far
        SENDING, ///< Sent; one was at least, so the rotors may turn
        STOPPED, ///< Refused, for good
    };

    /** @brief From the call of the timer, in a step: count the silence, and send four stops */
    void endHold();

    /**
     * @brief Send the speeds of the commands
     * @return OK, or FAILED when there is no output, or when gz-transport did not take them
     */
    [[nodiscard]] SendResult publish(const esc::EscCommands &commands);

  private:
    std::optional<gz::transport::Node::Publisher> m_publisher; ///< None before setOutput()
    double m_maxSpeed{0.0};                                    ///< Given by setOutput(), in rad/s
    State m_state{State::IDLE};
    bool m_areStopsLost{false}; ///< Whether the stops of the last hold did not leave
    std::atomic<std::uint32_t> m_silences{0};
    act::timer::Timer m_hold; ///< COMMAND_HOLD, on the logical clock
};

} // namespace quadrille::sim
