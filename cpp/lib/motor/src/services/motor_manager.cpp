#include "motor/services/motor_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "motor/utilities/thrust_curve.hpp"

#include <cmath>
#include <cstdint>

namespace quadrille::motor
{

MotorManager::MotorManager(diag::DiagManager &diag, esc::EscManager &esc, const MotorConfig &config)
    : m_logger(diag.createLogger("motor")),
      m_esc(esc),
      m_config(config)
{
}

bool MotorManager::init()
{
    // A release made before is dropped, whether the settings are valid or not. Before m_isReady,
    // so that no apply() sees the settings checked and that release
    cut();
    if (!isValid(m_config))
    {
        m_logger.error() << "not started: the order needs four outputs of the ESC, each once, "
                            "and the curve goes from 0 to 1";
        return false;
    }
    m_isReady = true;
    return true;
}

esc::EscManager::SendResult MotorManager::apply(const MotorThrusts &thrusts)
{
    // Read once: the four commands are all cut, or none is. With settings that are not checked,
    // nothing turns, and no output of the order is used
    bool isCutNow = !m_isReady || m_isCut.load();
    // Stops, unless the motors are released
    esc::EscCommands commands{};
    if (!isCutNow)
    {
        // A thrust that is not finite does not go through the curve, which would limit an
        // infinity: esc gets it as it is, and stops the four motors
        const auto commandOf = [this](float thrust) {
            return std::isfinite(thrust) ? commandFor(thrust, m_config.curve) : thrust;
        };
        commands.at(m_config.order.frontRight) = commandOf(thrusts.frontRight);
        commands.at(m_config.order.rearLeft) = commandOf(thrusts.rearLeft);
        commands.at(m_config.order.frontLeft) = commandOf(thrusts.frontLeft);
        commands.at(m_config.order.rearRight) = commandOf(thrusts.rearRight);
    }
    const esc::EscManager::SendResult result = m_esc.send(commands);
    if (result == esc::EscManager::SendResult::SILENT)
    {
        // The motors were stopped: only a release() may turn them again. esc has sent stops in
        // the place of these commands.
        const bool wasCut = m_isCut.exchange(true);
        m_ownCuts += wasCut ? 0 : 1;
        isCutNow = true;
    }

    // Once sent, so that the log does not delay the stops of a cut
    if (isCutNow != m_wasCut)
    {
        m_logger.info() << (isCutNow ? "cut: the motors are stopped" : "released");
        m_wasCut = isCutNow;
    }
    return result;
}

void MotorManager::cut()
{
    m_isCut.store(true);
}

void MotorManager::release()
{
    m_isCut.store(false);
}

bool MotorManager::isCut() const
{
    return m_isCut.load();
}

std::uint32_t MotorManager::ownCuts() const
{
    return m_ownCuts;
}

MotorSpin MotorManager::spin() const
{
    return m_config.spin;
}

} // namespace quadrille::motor
