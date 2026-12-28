#include "rc/linux/usb_radio_backend.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <span>

namespace quadrille::rc
{

UsbRadioBackend::UsbRadioBackend(time::Clocks clocks,
                                 diag::DiagManager &diag,
                                 AbsUsbRadioPort &port,
                                 std::span<const UsbRadioProfile> profiles)
    : m_timers(clocks.system),
      m_logger(diag.createLogger("rc")),
      m_port(port),
      m_profiles(profiles)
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
    look();
    if (m_radio != Radio::HELD)
    {
        return;
    }
    UsbRadioState state;
    const AbsUsbRadioPort::ReadResult result = m_port.read(state);
    if (result == AbsUsbRadioPort::ReadResult::GONE)
    {
        m_radio = Radio::NONE;
        m_logger.warning() << "radio gone";
        return;
    }
    // Not null: a radio is held.
    const UsbRadioProfile &profile = *m_port.profile();
    // Asked at each beat, a state read or not: a silence is told by what comes between two beats.
    const bool isStateTrue = !profile.sendsWhileStill || isSending();
    if (result == AbsUsbRadioPort::ReadResult::OK && isStateTrue)
    {
        ++m_frames;
        // Before its first report, a button held reads as up: the first state after it is the one
        // that the presses are told from, so that none is made of a button held all along.
        if (m_port.hasReported())
        {
            m_switches.update(state, profile.map);
        }
        m_listener->onFrame(channelsOf(state, profile.map, m_switches.positions()));
    }
    // Else no frame, rather than one that is not true: rc then has no link.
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
    if (m_radio != Radio::HELD)
    {
        lookForAny();
    }
    else if (m_port.openNewer(m_profiles) == AbsUsbRadioPort::OpenResult::OK)
    {
        onTaken();
    }
    // Else the one held goes on, whatever kept a newer one from being held: nothing changed.
}

void UsbRadioBackend::lookForAny()
{
    const Radio before = m_radio;
    switch (m_port.open(m_profiles))
    {
        case AbsUsbRadioPort::OpenResult::OK:
            onTaken();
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

void UsbRadioBackend::onTaken()
{
    m_radio = Radio::HELD;
    m_silence.restart();
    m_switches.restart();
    m_wasSending = false;
    m_isSaidSilent = false;
    m_listener->onSourceChanged();
    m_logger.info() << "radio found, move a stick if it stays silent: " << m_port.name();
}

bool UsbRadioBackend::isSending()
{
    const bool isSending = m_silence.isSending(m_port.transfers(), m_timers.now());
    // A radio just taken is not said silent: it did not send yet.
    if (m_wasSending && !isSending)
    {
        m_isSaidSilent = true;
        m_logger.warning() << "radio silent: it sends nothing any more, is it switched off?";
    }
    else if (isSending && m_isSaidSilent)
    {
        m_isSaidSilent = false;
        m_logger.info() << "radio sends again";
    }
    m_wasSending = isSending;
    return isSending;
}

} // namespace quadrille::rc
