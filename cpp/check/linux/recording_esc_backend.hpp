#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "flight_record.hpp"

#include <act_timer/abs_timer_manager.hpp>

#include <cstdint>
#include <vector>

namespace quadrille
{

/**
 * @brief An ESC that keeps the commands it is sent, as the speeds asked of the rotors, and passes
 *        them on to another one
 * @note The stops that the other one gives by itself, at the end of the hold, are not seen: they
 *       show on the rotors only.
 */
class RecordingEscBackend final : public esc::AbsEscBackend
{
  public:
    /**
     * @brief Constructor
     * @param backend What takes the commands; must outlive this one
     * @param logicalTimers The timers of the logical clock, whose time is read; must outlive the
     *        backend
     * @param maxSpeed The speed of a rotor at the command 1, in rad/s
     */
    RecordingEscBackend(esc::AbsEscBackend &backend,
                        const act::timer::AbsTimerManager &logicalTimers,
                        double maxSpeed);

    /** @copydoc esc::AbsEscBackend::start */
    [[nodiscard]] StartResult start() override;

    /** @copydoc esc::AbsEscBackend::send */
    [[nodiscard]] SendResult send(const esc::EscCommands &commands) override;

    /** @copydoc esc::AbsEscBackend::silences */
    [[nodiscard]] std::uint32_t silences() const override;

    /**
     * @brief Get the commands that the other backend took, each at the logical time of its send()
     * @note Once what sends is stopped.
     * @return The speeds asked, in the order of their times
     */
    [[nodiscard]] const std::vector<flight::Timed<flight::MotorSpeeds>> &commands() const;

  private:
    esc::AbsEscBackend &m_backend;
    const act::timer::AbsTimerManager &m_logicalTimers;
    const double m_maxSpeed;
    std::vector<flight::Timed<flight::MotorSpeeds>> m_commands;
};

} // namespace quadrille
