// rc-usb-check: the radio plugged into the laptop by USB, as the backend of rc reads it, to tell
// which input each stick and each switch moves. It holds the radio that rc would take, or with none
// the first joystick that is free, whatever its inputs, and says that it is not the radio. It then
// writes a line ten times a second: each axis with its code, its value and its range, the codes of
// the buttons pressed, the 14 channels that FS_I6S_MAP makes of them, in microseconds, and the
// commands that rc makes of the channels. The codes are those of linux/input-event-codes.h. The
// lines start once the radio has reported something. It says when it waits for that, when there is
// no radio, when another program holds it and when it is gone; it runs until SIGINT or SIGTERM
// (docs/process/tests.md).
//
// Usage: rc-usb-check

#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "rc/linux/evdev_radio_port.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "time/types/clocks.hpp"

#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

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
using quadrille::rc::UsbRadioMap;
using quadrille::rc::UsbRadioState;
using OpenResult = EvdevRadioPort::OpenResult;
using ReadResult = EvdevRadioPort::ReadResult;

/** @brief The time between two lines, which is the time a signal is waited for */
constexpr timespec LINE_PERIOD{.tv_sec = 0, .tv_nsec = 100'000'000};

/** @brief The periods of a line between two looks for a radio: a second */
constexpr unsigned LOOK_PERIODS = 10;

/** @brief What a radio gives, on one line */
std::string lineOf(const UsbRadioState &state)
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
    const quadrille::rc::RcChannels channels =
        quadrille::rc::channelsOf(state, quadrille::rc::FS_I6S_MAP);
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

/** @brief The radio read, looked for as long as none is held */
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

    /** @brief Write a line if a radio is held and has reported, or look for one, each second */
    void onPeriod()
    {
        if (m_last != OpenResult::OK)
        {
            look();
        }
        if (m_last != OpenResult::OK)
        {
            return;
        }
        UsbRadioState state;
        switch (m_port.read(state))
        {
            case ReadResult::OK:
                m_console.write(lineOf(state));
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
    /** @brief Look for a radio, once in LOOK_PERIODS, and tell what changed since the last look */
    void look()
    {
        const bool isTime = m_periods % LOOK_PERIODS == 0;
        ++m_periods;
        if (!isTime)
        {
            return;
        }
        // The radio first, as rc looks for it. With none, an empty map: any joystick is shown, also
        // one that FS_I6S_MAP refuses.
        const OpenResult radio = m_port.open(quadrille::rc::FS_I6S_MAP);
        const bool isRadio = radio != OpenResult::NONE;
        const OpenResult result = isRadio ? radio : m_port.open(UsbRadioMap{});
        if (m_last == result && m_isRadio == isRadio)
        {
            return;
        }
        m_last = result;
        m_isRadio = isRadio;
        switch (result)
        {
            case OpenResult::OK:
                m_isWaitTold = false;
                if (isRadio)
                {
                    m_logger.info() << "radio found: " << m_port.name();
                }
                else
                {
                    m_logger.warning()
                        << "no radio, but a joystick that rc does not take: " << m_port.name();
                }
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

    const quadrille::diag::Logger &m_logger;
    quadrille::diag::StdoutLogSink &m_console;
    EvdevRadioPort m_port;
    std::optional<OpenResult> m_last; ///< What was last told; empty before the first look
    bool m_isRadio{false};            ///< Whether it was told of the radio, not of a joystick
    unsigned m_periods{0};            ///< The periods spent with no radio held
    bool m_isWaitTold{false};         ///< Whether the wait of the radio held was told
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
    } while (sigtimedwait(&stopSignals, nullptr, &LINE_PERIOD) < 0);
    return EXIT_SUCCESS;
}
