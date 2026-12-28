#include "power/services/power_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/services/esc_manager.hpp"
#include "power/constants/power_timings.hpp"
#include "power/types/power_event.hpp"
#include "power/types/power_state.hpp"
#include "power/utilities/battery_voltage.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>

namespace quadrille::power
{

namespace
{

    /** @brief The rate of the voltage, one per round, in Hz */
    constexpr std::uint16_t VOLTAGE_HZ = 10;

    // Kept by the group, not copied: static.
    constexpr std::array<telemetry::ChannelSpec, 1> BATTERY_CHANNELS{
        {{.name = "voltage", .unit = "V", .scale = 0.01F}}};

} // namespace

PowerManager::PowerManager(time::Clocks clocks,
                           diag::DiagManager &diag,
                           telemetry::TelemetryNode &parent,
                           act::ao::AbsActiveObject<PowerEvent> &events,
                           esc::EscManager &esc)
    : m_clocks(clocks),
      m_logger(diag.createLogger("power")),
      m_events(events),
      m_esc(esc),
      m_node(parent.createNode("power")),
      m_battery(m_node.createGroup("battery", VOLTAGE_HZ, BATTERY_CHANNELS)),
      m_turnTimer(clocks.system, [this](act::timer::Timer::StartId start) { postTurnDue(start); })
{
}

bool PowerManager::init()
{
    // The ESC logs why they do not start.
    if (m_esc.startReports() != esc::EscManager::StartReportsResult::OK)
    {
        return false;
    }
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(PowerStart{});
    ACT_OS_ASSERT(isAccepted && "the queue of power holds the start, posted first");
    return true;
}

void PowerManager::handle(const PowerEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

PowerManager::Drops PowerManager::DropsOf(const esc::EscCounts &counts)
{
    Drops drops;
    for (const esc::EscAnswerCounts &output : counts)
    {
        drops.none += output.none;
        drops.wrongSize += output.wrongSize;
        drops.wrongChecksum += output.wrongChecksum;
        drops.allZero += output.allZero;
    }
    return drops;
}

void PowerManager::postTurnDue(act::timer::Timer::StartId start)
{
    // A wake-up: one at most waits, and the turns it stands for are not made up.
    if (m_turnDueWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(PowerTurnDue{start}))
    {
        // Refused, and counted by the object: the next turn due is posted, so that power does not
        // stall.
        m_turnDueWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void PowerManager::take(const PowerStart & /*start*/)
{
    m_turnTimer.startOnce(BOOT_DELAY);
}

void PowerManager::take(const PowerTurnDue &turnDue)
{
    // Cleared first: a turn due from now on is posted.
    m_turnDueWaits.exchange(false, std::memory_order_acq_rel);
    // A call that a pass had taken when the timer was started again.
    if (!m_turnTimer.isCurrent(turnDue.start))
    {
        return;
    }
    if (!m_isAsking)
    {
        m_isAsking = true;
        m_turnTimer.startPeriodic(TURN_PERIOD);
    }

    m_esc.turnReports();
    logFirstDrop();
    if (++m_turns == TURNS_PER_ROUND)
    {
        m_turns = 0;
        endRound();
    }
}

void PowerManager::logFirstDrop()
{
    const Drops drops = DropsOf(m_esc.answerCounts());
    // One turn judges one answer: one reason at most has grown.
    std::string_view reason;
    if (drops.none != m_drops.none)
    {
        reason = "none came";
    }
    else if (drops.wrongSize != m_drops.wrongSize)
    {
        reason = "wrong size";
    }
    else if (drops.wrongChecksum != m_drops.wrongChecksum)
    {
        reason = "wrong checksum";
    }
    else if (drops.allZero != m_drops.allZero)
    {
        reason = "all zero";
    }
    m_drops = drops;

    // At the pace of the turns, a silent output would flood the link of the logs: only the first
    // answer dropped is logged.
    if (!reason.empty() && m_state == PowerState::MEASURING && !m_isDropLogged)
    {
        m_isDropLogged = true;
        m_logger.warning() << "answer dropped: " << reason << "; the next ones are not logged";
    }
}

void PowerManager::endRound()
{
    const std::optional<float> voltage = batteryVoltageOf(m_esc.reports());
    if (!voltage.has_value())
    {
        onNoVoltage();
        return;
    }
    m_battery.publish(m_clocks.logical.now(), {*voltage});
    onVoltage(*voltage);
}

void PowerManager::onVoltage(float voltage)
{
    m_silentRounds = 0;
    m_lastVoltage = voltage;
    m_dropsAtVoltage = m_drops;
    if (m_state != PowerState::MEASURING)
    {
        m_state = PowerState::MEASURING;
        m_isDropLogged = false;
        m_logger.info() << "measuring: " << voltage << " V";
    }
}

void PowerManager::onNoVoltage()
{
    ++m_silentRounds;
    if (m_state == PowerState::STARTING && m_silentRounds == ROUNDS_BEFORE_NO_ANSWER)
    {
        m_logger.info() << "no voltage from the ESC yet: is it powered?";
    }
    else if (m_state == PowerState::MEASURING && m_silentRounds == ROUNDS_BEFORE_LOSS)
    {
        m_state = PowerState::LOST;
        const auto silence = std::chrono::duration_cast<std::chrono::milliseconds>(
            TURN_PERIOD * (ROUNDS_BEFORE_LOSS * TURNS_PER_ROUND));
        m_logger.warning() << "lost: no voltage for " << silence.count() << " ms, last "
                           << m_lastVoltage << " V; dropped: none came "
                           << m_drops.none - m_dropsAtVoltage.none << ", wrong size "
                           << m_drops.wrongSize - m_dropsAtVoltage.wrongSize << ", wrong checksum "
                           << m_drops.wrongChecksum - m_dropsAtVoltage.wrongChecksum
                           << ", all zero " << m_drops.allZero - m_dropsAtVoltage.allZero;
    }
}

} // namespace quadrille::power
