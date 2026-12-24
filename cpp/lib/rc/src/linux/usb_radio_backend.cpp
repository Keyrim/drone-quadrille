#include "rc/linux/usb_radio_backend.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

namespace quadrille::rc
{

UsbRadioBackend::UsbRadioBackend(time::Clocks clocks,
                                 diag::DiagManager &diag,
                                 AbsUsbRadioPort &port,
                                 const UsbRadioMap &map)
    : m_timers(clocks.system),
      m_logger(diag.createLogger("rc")),
      m_port(port),
      m_map(map)
{
}

AbsRcBackend::StartResult UsbRadioBackend::start(AbsRcBackendListener &listener)
{
    m_listener = &listener;
    m_beat.emplace(m_timers, [this](act::timer::Timer::StartId /*start*/) {
        m_listener->onReceivedFromInterrupt();
    });
    m_beat->startPeriodic(BEAT);
    return StartResult::OK;
}

void UsbRadioBackend::take()
{
    if (m_radio != Radio::HELD)
    {
        look();
    }
    if (m_radio != Radio::HELD)
    {
        return;
    }
    UsbRadioState state;
    switch (m_port.read(state))
    {
        case AbsUsbRadioPort::ReadResult::OK:
            ++m_frames;
            m_listener->onFrame(channelsOf(state, m_map));
            break;
        case AbsUsbRadioPort::ReadResult::WAITING:
            // No frame, rather than one that is not true: rc then has no link.
            break;
        case AbsUsbRadioPort::ReadResult::GONE:
            m_radio = Radio::NONE;
            m_logger.warning() << "radio gone";
            break;
    }
}

RcBackendCounters UsbRadioBackend::counters() const
{
    // Nothing but the frames: what the kernel gives has neither a checksum nor a line.
    RcBackendCounters counters;
    counters.validFrames = m_frames;
    return counters;
}

void UsbRadioBackend::stop()
{
    // Destroyed, and not stopped only: its destructor waits for the call in progress.
    m_beat.reset();
}

void UsbRadioBackend::look()
{
    const act::os::Clock::time_point now = m_timers.now();
    if (m_lastLook.has_value() && now - *m_lastLook < RETRY)
    {
        return;
    }
    m_lastLook = now;

    const Radio before = m_radio;
    switch (m_port.open(m_map))
    {
        case AbsUsbRadioPort::OpenResult::OK:
            m_radio = Radio::HELD;
            m_logger.info() << "radio found, move a stick if it stays silent: " << m_port.name();
            break;
        case AbsUsbRadioPort::OpenResult::NONE:
            m_radio = Radio::NONE;
            if (before != m_radio)
            {
                m_logger.warning() << "no radio: no joystick that this user may open is one; "
                                      "looked for again each second";
            }
            break;
        case AbsUsbRadioPort::OpenResult::TAKEN:
            m_radio = Radio::TAKEN;
            if (before != m_radio)
            {
                m_logger.warning()
                    << "radio taken by another program: looked for again each second";
            }
            break;
    }
}

} // namespace quadrille::rc
