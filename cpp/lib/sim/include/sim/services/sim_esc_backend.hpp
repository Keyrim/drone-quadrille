#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "sim/constants/step_link.hpp"

#include <act_timer/timer.hpp>

#include <array>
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
 * @brief The ESC of a simulated drone: the four commands, kept as speeds of the rotors until the
 *        answer of a step takes them
 * @note Gazebo holds the last speeds for ever. So the hold is a timer of the logical clock, started
 *       again at each command, whose end gives four stops. While Gazebo is paused, the hold stands
 *       still too.
 * @note It has no lock of its own: send(), the end of the hold and takeSpeeds() are called in the
 *       thread of the steps only, and stop() once that thread has ended.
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
     * @brief Give the highest speed of a rotor
     * @note Before start().
     * @param maxSpeed The speed of a rotor at the command 1, in rad/s; above 0 and finite, else
     *        start() fails
     */
    void setMaxSpeed(double maxSpeed);

    /**
     * @brief Take the speeds to give to Gazebo: those of the last command, or four stops when its
     *        hold ended
     * @return The speeds of the rotors, in rad/s; none when nothing is new since the last call
     */
    [[nodiscard]] std::optional<std::array<double, ROTORS>> takeSpeeds();

    /** @brief Refuse the commands from now on, for good, and give no speeds any more */
    void stop();

  public:
    /**
     * @brief Accept the commands from now on; no speeds are given before the first one, as Gazebo
     *        starts with its rotors at rest
     * @note Before the first step that sends.
     * @return OK; NO_OUTPUT with a highest speed not above 0 or not finite; BUSY when it was
     *         started, or stopped, already
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Keep the speeds of the commands, in place of those not taken yet, and start the hold
     *        again
     * @param commands One command per motor, each from 0 to 1
     * @return OK; FAILED when it is not started, or stopped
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
        STARTED, ///< Taken
        STOPPED, ///< Refused, for good
    };

    /** @brief From the call of the timer, in a step: count the silence, and give four stops */
    void endHold();

  private:
    double m_maxSpeed{0.0}; ///< Given by setMaxSpeed(), in rad/s
    State m_state{State::IDLE};
    std::optional<std::array<double, ROTORS>> m_speeds; ///< Not taken yet
    std::atomic<std::uint32_t> m_silences{0};
    act::timer::Timer m_hold; ///< COMMAND_HOLD, on the logical clock
};

} // namespace quadrille::sim
