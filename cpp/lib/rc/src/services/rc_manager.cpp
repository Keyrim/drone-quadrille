#include "rc/services/rc_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/types/rc_event.hpp"
#include "rc/types/rc_state.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <span>
#include <variant>

namespace quadrille::rc
{

namespace
{

    /** @brief The rate of the frames of the receiver, one every 7 ms, in Hz */
    constexpr std::uint16_t FRAME_HZ = 143;

    /** @brief The value of a count of a stick, which goes from -1 to 1 at most */
    constexpr float STICK_SCALE = 0.0001F;

    // Kept by the group, not copied: static.
    constexpr std::array<telemetry::ChannelSpec, 6> COMMAND_CHANNELS{
        {{.name = "roll", .unit = "", .scale = STICK_SCALE},
         {.name = "pitch", .unit = "", .scale = STICK_SCALE},
         {.name = "yaw", .unit = "", .scale = STICK_SCALE},
         {.name = "throttle", .unit = "", .scale = STICK_SCALE},
         {.name = "armed", .unit = "", .scale = 1.0F},
         {.name = "angle", .unit = "", .scale = 1.0F}}};

} // namespace

RcManager::RcManager(time::Clocks clocks,
                     diag::DiagManager &diag,
                     telemetry::TelemetryNode &parent,
                     act::ao::AbsActiveObject<RcEvent> &events,
                     AbsRcBackend &backend,
                     std::span<AbsRcListener *const> listeners)
    : m_clocks(clocks),
      m_logger(diag.createLogger("rc")),
      m_events(events),
      m_backend(backend),
      m_listeners(listeners),
      m_node(parent.createNode("rc")),
      m_commands(m_node.createGroup("commands", FRAME_HZ, COMMAND_CHANNELS)),
      m_lossTimer(clocks.system,
                  [this](act::timer::Timer::StartId start) { post(RcLossTimeout{start}); })
{
}

bool RcManager::init()
{
    if (m_backend.start(*this) != AbsRcBackend::StartResult::OK)
    {
        m_logger.error() << "not started: no line";
        return false;
    }
    return true;
}

void RcManager::handle(const RcEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void RcManager::onReceivedFromInterrupt()
{
    // A wake-up: one at most waits, and its handling takes every byte that came.
    if (m_receivedWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(RcReceived{}))
    {
        // Refused, and counted by the object: the next bytes are posted, so that rc does not
        // stall.
        m_receivedWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void RcManager::post(const RcEvent &event)
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(event);
    ACT_OS_ASSERT(isAccepted && "the queue of rc holds every event that can wait");
}

void RcManager::take(const RcReceived & /*received*/)
{
    // Cleared first: bytes that come from now on are posted, and taken in a turn of their own.
    m_receivedWaits.exchange(false, std::memory_order_acq_rel);
    m_backend.take();
}

void RcManager::take(const RcLossTimeout &timeout)
{
    // The frames first, as the bytes that came before this event may still wait behind it: a frame
    // taken now keeps the link up, and starts the timer again, so that this call is dropped.
    m_backend.take();
    if (!m_lossTimer.isCurrent(timeout.start) || m_state != RcState::RECEIVING)
    {
        return;
    }
    const auto silence =
        std::chrono::duration_cast<std::chrono::milliseconds>(m_clocks.system.now() - m_lastFrame);
    m_logger.warning() << "lost: no valid frame for " << silence.count() << " ms, "
                       << m_droppedSinceFrame << " frames dropped since";
    change(RcState::LOST);
}

void RcManager::onFrame(const RcChannels &channels)
{
    m_lastFrame = m_clocks.system.now();
    m_droppedSinceFrame = 0;
    m_lossTimer.startOnce(LOSS_TIMEOUT);
    if (m_state != RcState::RECEIVING)
    {
        if (m_state == RcState::LOST)
        {
            m_logger.info() << "receiving again";
        }
        else
        {
            m_logger.info() << "receiving";
        }
        m_dropLogged = false;
        change(RcState::RECEIVING);
    }
    const RcCommands commands = scaling::commandsOf(channels);
    const act::os::Clock::time_point time = m_clocks.logical.now();
    // The sticks to every listener first: whoever acts on a switch has those of the same frame.
    tell(RcSticksData{.time = time, .sticks = scaling::sticksOf(commands), .channels = channels});
    tell(RcSwitchesData{.state = RcState::RECEIVING,
                        .time = time,
                        .switches = scaling::switchesOf(commands)});
    m_commands.publish(time,
                       {commands.roll,
                        commands.pitch,
                        commands.yaw,
                        commands.throttle,
                        commands.armed ? 1.0F : 0.0F,
                        commands.angle ? 1.0F : 0.0F});
}

void RcManager::onFrameDropped()
{
    ++m_droppedSinceFrame;
    if (!m_dropLogged)
    {
        // At the rate of the frames, a noisy line would flood the link of the logs: only the
        // first frame dropped since the start, or since the link last came up, is logged; the
        // others are counted by the backend.
        m_dropLogged = true;
        m_logger.warning()
            << "frame dropped: wrong checksum; the next ones are counted, not logged, until the "
               "link next comes up";
    }
}

void RcManager::onSourceChanged()
{
    if (m_state != RcState::RECEIVING)
    {
        return;
    }
    // Not left to the timer: the frames of the new radio would start it again, and what the old one
    // told would be taken for a move of the switches of the new one.
    m_lossTimer.stop();
    m_logger.warning() << "lost: another radio takes over";
    change(RcState::LOST);
}

void RcManager::change(RcState state)
{
    m_state = state;
    tell(RcSwitchesData{.state = state, .time = m_clocks.logical.now(), .switches = {}});
}

void RcManager::tell(const RcSticksData &data)
{
    for (AbsRcListener *const listener : m_listeners)
    {
        listener->onRcSticks(data);
    }
}

void RcManager::tell(const RcSwitchesData &data)
{
    for (AbsRcListener *const listener : m_listeners)
    {
        listener->onRcSwitches(data);
    }
}

} // namespace quadrille::rc
