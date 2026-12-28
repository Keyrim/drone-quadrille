// rc-usb-check: the radio plugged into the laptop by USB, as the backend of rc reads it, to tell
// which input each stick, each switch and each button moves. It holds the radio that rc would take,
// one of USB_RADIO_PROFILES, or with none the last joystick plugged in that is free, whatever its
// inputs, and says that rc does not take it. As rc, it goes to a radio plugged in after that,
// within a second. It writes a line ten times a second: each axis with its code, its value and its
// range, the codes of the buttons pressed, the 14 channels that rc makes of them, in microseconds,
// and the commands that it makes of the channels. Those of a joystick that rc does not take are
// made with FS_I6S_MAP. The codes are those of linux/input-event-codes.h. The lines start once the
// radio has reported something, when its profile asks for it; else at once, and a press of a button
// then counts once it has. It says when it waits for the lines to start, when there is no radio,
// when another program holds it and when it is gone; it runs until SIGINT or SIGTERM
// (docs/process/tests.md).
//
// Usage: rc-usb-check

#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "rc/linux/evdev_radio_port.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/linux/usb_switches.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "time/types/clocks.hpp"

#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <format>
#include <iostream>
#include <iterator>
#include <optional>
#include <string>
#include <system_error>

namespace
{

using quadrille::rc::EvdevRadioPort;
using quadrille::rc::UsbAxis;
using quadrille::rc::UsbRadioProfile;
using quadrille::rc::UsbRadioState;
using OpenResult = EvdevRadioPort::OpenResult;
using ReadResult = EvdevRadioPort::ReadResult;

/** @brief The time between two reads, which is the time a signal is waited for: a button pressed
 *         between two lines moves its switch, as with rc, which reads each 7 ms */
constexpr timespec READ_PERIOD{.tv_sec = 0, .tv_nsec = 10'000'000};

/** @brief The reads between two lines: a tenth of a second */
constexpr unsigned LINE_PERIODS = 10;

/** @brief The reads between two looks for a radio: a second */
constexpr unsigned LOOK_PERIODS = 100;

/** @brief Any joystick: its map is empty, so that one that rc does not take is shown too */
constexpr std::array<UsbRadioProfile, 1> ANY_JOYSTICK{};

/**
 * @brief What a radio gives, on one line
 * @param state Where its inputs are
 * @param channels The channels made of them
 * @return The line, with its end
 */
std::string lineOf(const UsbRadioState &state, const quadrille::rc::RcChannels &channels)
{
    std::string line{"axes"};
    const auto out = std::back_inserter(line);
    for (std::size_t code = 0; code < state.axes.size(); ++code)
    {
        const std::optional<UsbAxis> &axis = state.axes.at(code);
        if (axis.has_value())
        {
            std::format_to(out, " {:#04x}={} [{}..{}]", code, axis->value, axis->min, axis->max);
        }
    }
    line += " | buttons";
    for (std::size_t code = 0; code < state.pressed.size(); ++code)
    {
        if (state.pressed.test(code))
        {
            std::format_to(out, " {:#05x}", code);
        }
    }
    line += " | channels";
    for (const std::uint16_t channel : channels)
    {
        std::format_to(out, " {}", channel);
    }
    const quadrille::rc::RcCommands commands = quadrille::rc::scaling::commandsOf(channels);
    std::format_to(out,
                   " | roll {:.2f} pitch {:.2f} throttle {:.2f} yaw {:.2f} {}, {}\n",
                   commands.roll,
                   commands.pitch,
                   commands.throttle,
                   commands.yaw,
                   commands.armed ? "armed" : "not armed",
                   commands.angle ? "angle" : "acro");
    return line;
}

/** @brief The radio read, looked for as long as none is held, then a newer one */
class RadioReader
{
  public:
    /**
     * @brief Constructor
     * @param logger What tells the changes: no radio, taken, found, gone; must outlive the reader
     * @param console Where the lines of the radio are written, longer than those of a log; must
     *        outlive the reader
     */
    RadioReader(const quadrille::diag::Logger &logger, quadrille::diag::StdoutLogSink &console)
        : m_logger(logger),
          m_console(console)
    {
    }

    /** @brief Look for a radio, or for a newer one, once in LOOK_PERIODS; read the one held, and
     *         write a line once in LINE_PERIODS */
    void onPeriod()
    {
        if (m_periods % LOOK_PERIODS == 0)
        {
            look();
        }
        ++m_periods;
        if (m_last != OpenResult::OK)
        {
            return;
        }
        UsbRadioState state;
        switch (m_port.read(state))
        {
            case ReadResult::OK:
                show(state);
                break;
            case ReadResult::WAITING:
                if (!m_isWaitTold)
                {
                    m_isWaitTold = true;
                    m_logger.info() << "waiting for the first report: move a stick";
                }
                break;
            case ReadResult::GONE:
                m_logger.warning() << (m_isRadio ? "radio gone" : "joystick gone");
                m_last = OpenResult::NONE;
                m_isRadio = false;
                break;
        }
    }

  private:
    /** @brief Move the switches that the buttons play, and write a line, once in LINE_PERIODS */
    void show(const UsbRadioState &state)
    {
        const quadrille::rc::UsbRadioMap &map =
            m_isRadio ? m_port.profile()->map : quadrille::rc::FS_I6S_MAP;
        // As rc: before that, a button held reads as up, and would make a press.
        if (m_port.hasReported())
        {
            m_switches.update(state, map);
        }
        if (m_reads % LINE_PERIODS == 0)
        {
            m_console.write(
                lineOf(state, quadrille::rc::channelsOf(state, map, m_switches.positions())));
        }
        ++m_reads;
    }

    /** @brief Look for a radio, or for a newer one than what is held, and tell what changed since
     *         the last look */
    void look()
    {
        if (m_last == OpenResult::OK)
        {
            // What is held goes on when there is none.
            if (m_port.openNewer(quadrille::rc::USB_RADIO_PROFILES) == OpenResult::OK)
            {
                onFound(true);
            }
            return;
        }
        // The radio first, as rc looks for it.
        const OpenResult radio = m_port.open(quadrille::rc::USB_RADIO_PROFILES);
        const bool isRadio = radio != OpenResult::NONE;
        const OpenResult result = isRadio ? radio : m_port.open(ANY_JOYSTICK);
        if (m_last == result && m_isRadio == isRadio)
        {
            return;
        }
        m_last = result;
        m_isRadio = isRadio;
        switch (result)
        {
            case OpenResult::OK:
                onFound(isRadio);
                break;
            case OpenResult::NONE:
                m_logger.warning() << "no radio: no joystick that this user may open; waiting";
                break;
            case OpenResult::TAKEN:
                m_logger.warning() << (isRadio ? "radio taken by another program; waiting"
                                               : "no radio, but a joystick taken by another "
                                                 "program; waiting");
                break;
        }
    }

    /**
     * @brief A joystick is held: forget the one before, and tell which one it is
     * @param isRadio Whether it is a radio that rc takes
     */
    void onFound(bool isRadio)
    {
        m_isRadio = isRadio;
        m_isWaitTold = false;
        m_reads = 0;
        m_switches.restart();
        if (isRadio)
        {
            m_logger.info() << "radio found: " << m_port.name();
        }
        else
        {
            m_logger.warning() << "no radio, but a joystick that rc does not take: "
                               << m_port.name();
        }
    }

    const quadrille::diag::Logger &m_logger;
    quadrille::diag::StdoutLogSink &m_console;
    EvdevRadioPort m_port;
    std::optional<OpenResult> m_last;      ///< What was last told; empty before the first look
    bool m_isRadio{false};                 ///< Whether it was told of the radio, not of a joystick
    unsigned m_periods{0};                 ///< The periods passed
    bool m_isWaitTold{false};              ///< Whether the wait of the radio held was told
    unsigned m_reads{0};                   ///< The states read of the radio held
    quadrille::rc::UsbSwitches m_switches; ///< Those that the buttons of the radio held play
};

/**
 * @brief Block SIGINT and SIGTERM in this thread, and in each thread it makes from now on, so
 *        that main() waits for them
 * @return The signals blocked
 */
sigset_t blockStopSignals()
{
    sigset_t signals{};
    sigemptyset(&signals);
    sigaddset(&signals, SIGINT);
    sigaddset(&signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &signals, nullptr);
    return signals;
}

} // namespace

int main()
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // Both clocks are real time: the timers are the one manager of the program, given for both, and
    // a thread that does not start is the one exception of the laptop (CPP-5).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        // No logs yet: they read the time.
        std::cerr << "rc-usb-check: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    const quadrille::time::Clocks clocks{.system = timers, .logical = timers};

    quadrille::diag::StdoutLogSink console;
    quadrille::diag::DiagManager diag{clocks, console};
    if (!diag.init())
    {
        return EXIT_FAILURE;
    }
    const quadrille::diag::Logger &logger = diag.rootLogger();
    logger.info() << "rc-usb-check started";

    // This thread does it all, between two waits for a signal.
    RadioReader reader{logger, console};
    do
    {
        reader.onPeriod();
    } while (sigtimedwait(&stopSignals, nullptr, &READ_PERIOD) < 0);
    return EXIT_SUCCESS;
}
