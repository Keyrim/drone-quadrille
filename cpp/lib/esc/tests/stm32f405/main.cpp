// esc-board-check: the four outputs of the ESC, turned by the keys sent through the probe, and
// its telemetry, read on USART2, watched on RTT. PROPELLERS REMOVED. `scripts/logs.sh stm32f405`
// shows the logs, and sends the keys. It sends stops from its start: nothing turns before a key. It
// grades nothing: the person at the bench looks at the lines, or at the motors.
//
//   s  the sequence: stopped 3 s, each output alone 2 s, then stopped 1 s, the four 2 s
//   r  the output 1 with a new command at 1 kHz for 10 s, at 100 Hz for 10 s, then none
//      for 1 s: the motor stops 30 ms after the last one, and `esc` logs the silence at
//      the next command
//   k  the output 1 for 2 s, then every interrupt masked, for good, as a processor that
//      is stuck: no frame leaves any more
//   c  each output in its turn, from 0 to 0.15 at 0.01 a second, the command logged each 0.01
//   v  stops, and the telemetry of the ESC asked, one output each 25 ms, for 10 s
//   w  the sequence of `s`, the telemetry asked as in `v`
//
// At the end of each second of `v` and of `w`, the check logs a table: for each output its report,
// then its requests and how their answers were judged, counted since the key, and after the
// fourth, what the port of the telemetry counted since the key. The outputs are logged one by one,
// in the last 100 ms of the second, so that a table of `w` is that of the phase that ends. The end
// of a test logs no table: the last one is that of its last whole second, or of the outputs already
// logged, when a key stops it in the last 100 ms of a second. A telemetry line that does not start
// is logged by `esc` at the start: the other keys work.
//
// A motor turns at a command of 0.08 but in `c`. A test starts only by its key, from its start:
// alone in its millisecond, ends of line apart, and after one second at rest with no key at all.
// Any other key at rest starts this second again; the first key of a test ignored is logged.
//
// To stop the motors: any key, at once, Enter and the keys above included. Ctrl-C in
// `scripts/logs.sh` stops them too, by the last key it sends, unless the connection is lost. Once
// `k` has stuck the processor, no key works: cut the power of the ESC. Only if it cannot be cut,
// end `scripts/logs.sh` by Ctrl-C, then run it again, which resets the board. With the connection
// lost, no key works: cut the power of the ESC first. `scripts/logs.sh` may not reach the board.
//
// Through a pipe, a key is sent after this second, which the reset starts, and with no end of line,
// which would stop the test if it came a millisecond later:
//   (sleep 5; printf s) | scripts/logs.sh stm32f405
//
// `esc` logs that frames were lost; the check logs how many since the start, the late ones and
// those cut by an error of the DMA apart: at the end of each test, before `k` sticks the processor,
// and, when no test runs, if one of the two has changed, looked at each second and at each key. At
// the start, before the first key, the check logs the share of the processor that the frames take:
// how many times a loop runs in 20 ms before the backend is started, and after, the best of five
// windows each time, as the probe halts the processor while it connects. This is the cost of
// the interrupts that send the stops, without that of the commands of a loop.

#include "bench_keys.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/esc_manager.hpp"
#include "esc/services/esc_report_line.hpp"
#include "esc/stm32f405/tim3_dshot_backend.hpp"
#include "motor_sequence.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"
#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/stm32f405/usart_port.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <SEGGER_RTT.h>
#include <portmacro.h>
#include <projdefs.h>
#include <stm32f4xx.h>
#include <task.h>

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace
{

using quadrille::esc::BenchKeys;
using quadrille::esc::ESC_OUTPUTS;
using quadrille::esc::EscAnswerCounts;
using quadrille::esc::EscCommands;
using quadrille::esc::EscCounts;
using quadrille::esc::EscReport;

/** @brief The priority of the task: that of attitude, whose loop sends the commands in flight */
constexpr UBaseType_t CHECK_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The depth of the stack of the task, in words: 4 KB */
constexpr std::size_t CHECK_STACK_DEPTH = 1024;

/** @brief The turns of the task in a second: one each millisecond */
constexpr std::uint32_t TURNS_PER_SECOND = 1000;
// The second with no key before a test, as told to the person at the bench, is counted in turns.
static_assert(BenchKeys::QUIET_TURNS == TURNS_PER_SECOND);

/** @brief The names of the outputs, in the logs */
constexpr std::array<std::string_view, ESC_OUTPUTS> OUTPUT_NAMES{
    "output 1", "output 2", "output 3", "output 4"};

/** @brief The four motors stopped */
constexpr EscCommands STOPS{};

/** @brief The command of a motor that turns */
constexpr float LEVEL = 0.08F;

/** @brief The output 1 alone */
constexpr EscCommands OUTPUT_1{LEVEL, 0.0F, 0.0F, 0.0F};

constexpr std::uint32_t FAST_END = 10 * TURNS_PER_SECOND;              ///< The end of the 1 kHz
constexpr std::uint32_t SLOW_END = FAST_END + (10 * TURNS_PER_SECOND); ///< The end of the 100 Hz
constexpr std::uint32_t SILENCE_END = SLOW_END + TURNS_PER_SECOND;     ///< The end with no command
constexpr std::uint32_t SLOW_EVERY = 10; ///< The turns between two commands, at 100 Hz

/** @brief The turns of the output 1 before the processor is stuck */
constexpr std::uint32_t STUCK_AFTER = 2 * TURNS_PER_SECOND;

/** @brief The step of the command logged as an output climbs, one a second */
constexpr float CLIMB_STEP = 0.01F;

/** @brief The turns from 0 to the last command of the climb, 0.15 */
constexpr std::uint32_t CLIMB_TURNS = 15 * TURNS_PER_SECOND;

/** @brief The turns between two turns of the reports: 25 ms */
constexpr std::uint32_t REPORT_EVERY = 25;

/** @brief The turns of the reports alone */
constexpr std::uint32_t REPORTS_END = 10 * TURNS_PER_SECOND;

/** @brief The turn of each second that logs the output 1; each next turn of the reports logs the
 *         next output */
constexpr std::uint32_t FIRST_LOG_TURN = 900;

// The four outputs are logged on turns of the reports, the last one on that which ends the second.
static_assert(TURNS_PER_SECOND % REPORT_EVERY == 0);
static_assert(FIRST_LOG_TURN + (ESC_OUTPUTS * REPORT_EVERY) == TURNS_PER_SECOND);

/** @brief The time the loop that measures the share of the processor runs */
constexpr act::os::Clock::duration LOAD_WINDOW = std::chrono::milliseconds{20};

/** @brief The windows of each measure of this share, whose best one counts: the probe that has just
 *         reset the board halts the processor in one or two of them */
constexpr int LOAD_WINDOWS = 5;

/** @brief What the task sends, picked by a key */
enum class Mode : std::uint8_t
{
    STOPPED,         ///< Stops, until a key
    SEQUENCE,        ///< Each output in its turn, then the four
    RATES,           ///< The output 1, with less and less commands
    STUCK,           ///< The output 1, then a processor that is stuck
    CLIMB,           ///< Each output in its turn, its command climbing from 0
    REPORTS,         ///< Stops, with the reports read
    SEQUENCE_REPORTS ///< The sequence, with the reports read
};

/** @brief The keys that start a test, those that Bench::ModeOf() knows */
constexpr std::string_view TEST_KEYS = "srkcvw";

/** @brief The bench: a turn each millisecond, which reads the keys, then sends the commands of the
 *         mode they picked */
class Bench
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the bench
     * @param esc Where the commands go, and what reads the reports; must outlive the bench
     * @param backend What counts the frames lost, the backend of esc; must outlive the bench
     * @param reportPort The port of the telemetry line, for its counts; must outlive the bench
     */
    Bench(quadrille::diag::DiagManager &diag,
          quadrille::esc::EscManager &esc,
          const quadrille::esc::Tim3DshotBackend &backend,
          const quadrille::uart::AbsUartPort &reportPort)
        : m_logger(diag.rootLogger().createSubLogger("esc-check")),
          m_esc(esc),
          m_backend(backend),
          m_reportPort(reportPort)
    {
    }

    /** @brief A turn; the first ones send stops */
    void turn()
    {
        readKeys();
        const std::optional<EscCommands> commands = commandsOfTurn();
        ++m_turn;
        if (commands.has_value())
        {
            // The manager logs what fails.
            static_cast<void>(m_esc.send(*commands));
        }
    }

  private:
    /** @brief Take the keys received, and do what they ask */
    void readKeys()
    {
        bool hasKey = false;
        for (int key = SEGGER_RTT_GetKey(); key >= 0; key = SEGGER_RTT_GetKey())
        {
            hasKey = true;
            m_keys.take(static_cast<char>(key));
        }
        if (hasKey)
        {
            m_turn = 0; // At rest too, whatever they ask: the lost frames are looked at at each key
        }
        const BenchKeys::Answer answer = m_keys.endTurn(m_mode != Mode::STOPPED);
        switch (answer.action)
        {
            case BenchKeys::Action::STOP:
                stop();
                break;
            case BenchKeys::Action::START:
                enter(ModeOf(answer.key));
                break;
            case BenchKeys::Action::TELL_IGNORED:
                m_logger.warning()
                    << "key ignored: a test needs its key alone, after 1 s with no key";
                break;
            case BenchKeys::Action::NONE:
                break;
        }
    }

    /** @return The mode that a key picks: STOPPED for one that is not a command */
    static Mode ModeOf(char key)
    {
        switch (key)
        {
            case 's':
                return Mode::SEQUENCE;
            case 'r':
                return Mode::RATES;
            case 'k':
                return Mode::STUCK;
            case 'c':
                return Mode::CLIMB;
            case 'v':
                return Mode::REPORTS;
            case 'w':
                return Mode::SEQUENCE_REPORTS;
            default:
                return Mode::STOPPED;
        }
    }

    /** @brief Start a mode, from its first turn */
    void enter(Mode mode)
    {
        m_mode = mode;
        m_turn = 0;
    }

    /** @brief End a test: stop the motors, and log the frames lost */
    void stop()
    {
        enter(Mode::STOPPED);
        m_logger.info() << "stopped";
        logLostFrames();
    }

    /** @brief Log how many frames were lost since the start, by each of the two causes */
    void logLostFrames()
    {
        m_lateFrames = m_backend.lateFrames();
        m_dmaErrors = m_backend.dmaErrors();
        m_logger.info() << "lost frames since the start: " << m_lateFrames << " late, "
                        << m_dmaErrors << " cut by an error of the DMA";
    }

    /** @brief At rest, log the frames lost if there are new ones; looked at each second and at each
     *         key, not each turn: every frame may be lost */
    void followLostFrames()
    {
        if (m_turn % TURNS_PER_SECOND == 0 &&
            (m_backend.lateFrames() != m_lateFrames || m_backend.dmaErrors() != m_dmaErrors))
        {
            logLostFrames();
        }
    }

    /** @brief One turn in REPORT_EVERY, make a turn of the reports; on the last ones of each
     *         second, log an output, its counts being the requests made before this turn, and
     *         their answers, the last one judged by it. The first turn of a test gives where
     *         they start */
    void readReports()
    {
        if (m_turn % REPORT_EVERY != 0)
        {
            return;
        }
        const EscCounts before = m_esc.answerCounts();
        m_esc.turnReports();
        EscCounts counts = m_esc.answerCounts();
        for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
        {
            counts.at(output).requests = before.at(output).requests;
        }
        if (m_turn == 0)
        {
            m_countsAtKey = counts;
            m_portCountsAtKey = m_reportPort.counters();
        }
        const std::uint32_t turnOfSecond = m_turn % TURNS_PER_SECOND;
        if (turnOfSecond >= FIRST_LOG_TURN)
        {
            const std::size_t output = (turnOfSecond - FIRST_LOG_TURN) / REPORT_EVERY;
            logReport(OUTPUT_NAMES.at(output), m_esc.reports().at(output));
            logCounts(OUTPUT_NAMES.at(output), counts.at(output), m_countsAtKey.at(output));
            if (output == ESC_OUTPUTS - 1)
            {
                logPortCounts();
            }
        }
    }

    /** @brief Log the report of an output, its whole values without decimals; its counts make a
     *         second line, as both are longer than a line of log */
    void logReport(std::string_view name, const std::optional<EscReport> &report)
    {
        if (!report.has_value())
        {
            m_logger.info() << name << ": no report";
            return;
        }
        m_logger.info() << name << ": " << report->voltage << " V, "
                        << std::lround(report->temperature) << " degC, " << report->current
                        << " A, " << std::lround(report->consumption) << " mAh, "
                        << std::lround(report->electricalSpeed) << " erpm";
    }

    /** @brief Log the counts of an output since the key, and the size of its last answer of a
     *         wrong size, 0 with none since the key */
    void logCounts(std::string_view name, const EscAnswerCounts &now, const EscAnswerCounts &atKey)
    {
        const std::uint32_t wrongSize = now.wrongSize - atKey.wrongSize;
        m_logger.info() << name << ": " << now.requests - atKey.requests << " asked, "
                        << now.valid - atKey.valid << " valid, " << now.none - atKey.none
                        << " none, " << wrongSize << " wrong size (last "
                        << (wrongSize != 0 ? now.lastWrongSize : 0U) << "), "
                        << now.wrongChecksum - atKey.wrongChecksum << " wrong checksum, "
                        << now.allZero - atKey.allZero << " all zero";
    }

    /** @brief Log what the port of the telemetry counted since the key: a wrong baud rate or noise
     *         show there */
    void logPortCounts()
    {
        const quadrille::uart::UartCounters now = m_reportPort.counters();
        m_logger.info() << "telemetry port: " << now.overruns - m_portCountsAtKey.overruns
                        << " overruns, " << now.lineErrors - m_portCountsAtKey.lineErrors
                        << " line errors, " << now.laps - m_portCountsAtKey.laps << " laps";
    }

    /** @return The commands to send in this turn, if any */
    std::optional<EscCommands> commandsOfTurn()
    {
        switch (m_mode)
        {
            case Mode::SEQUENCE:
                return sequence();
            case Mode::RATES:
                return rates();
            case Mode::STUCK:
                return stuck();
            case Mode::CLIMB:
                return climb();
            case Mode::REPORTS:
                return reportsAlone();
            case Mode::SEQUENCE_REPORTS:
                return sequenceWithReports();
            case Mode::STOPPED:
                followLostFrames();
                break;
        }
        return STOPS;
    }

    /** @return The commands of the phase that runs, logged as it starts */
    EscCommands sequence()
    {
        const std::size_t phase = phaseAt(m_sequence, std::chrono::milliseconds{m_turn});
        if (phase + 1 == m_sequence.size())
        {
            stop();
            return STOPS;
        }
        if (m_turn == 0 || phase != m_phase)
        {
            m_phase = phase;
            m_logger.info() << "sequence: " << m_sequence.at(phase).name;
        }
        return m_sequence.at(phase).levels;
    }

    /** @return Stops, the reports read until REPORTS_END */
    EscCommands reportsAlone()
    {
        if (m_turn == 0)
        {
            m_logger.info() << "reports, the motors stopped";
        }
        readReports();
        if (m_turn == REPORTS_END)
        {
            stop();
        }
        return STOPS;
    }

    /** @return The commands of the sequence, the reports read as it runs */
    EscCommands sequenceWithReports()
    {
        readReports();
        return sequence();
    }

    /** @return The output 1, at each turn, then one turn in SLOW_EVERY, then nothing */
    std::optional<EscCommands> rates()
    {
        if (m_turn == 0)
        {
            m_logger.info() << "output 1: commands at 1 kHz";
        }
        if (m_turn < FAST_END)
        {
            return OUTPUT_1;
        }
        if (m_turn == FAST_END)
        {
            m_logger.info() << "output 1: commands at 100 Hz";
        }
        if (m_turn < SLOW_END)
        {
            return m_turn % SLOW_EVERY == 0 ? std::optional{OUTPUT_1} : std::nullopt;
        }
        if (m_turn == SLOW_END)
        {
            m_logger.info()
                << "output 1: no command any more, it stops 30 ms after the last command";
        }
        if (m_turn < SILENCE_END)
        {
            return std::nullopt;
        }
        stop();
        return STOPS;
    }

    /** @return The output 1, until the processor is stuck: it then never returns */
    EscCommands stuck()
    {
        if (m_turn == 0)
        {
            m_logger.info() << "output 1, then a stuck processor";
        }
        if (m_turn == STUCK_AFTER)
        {
            logLostFrames();
            m_logger.info() << "stuck: every interrupt masked, for good; cut the power of the ESC "
                               "before the board is reset";
            __disable_irq();
            for (;;)
            {
            }
        }
        return OUTPUT_1;
    }

    /** @return The output that climbs, its command logged at each step */
    EscCommands climb()
    {
        const std::size_t output = m_turn / (CLIMB_TURNS + 1);
        const std::uint32_t turn = m_turn % (CLIMB_TURNS + 1);
        if (output == ESC_OUTPUTS)
        {
            stop();
            return STOPS;
        }
        const float command =
            CLIMB_STEP * static_cast<float>(turn) / static_cast<float>(TURNS_PER_SECOND);
        if (turn % TURNS_PER_SECOND == 0)
        {
            m_logger.info() << OUTPUT_NAMES.at(output) << ": " << command;
        }
        EscCommands commands{};
        commands.at(output) = command;
        return commands;
    }

  private:
    quadrille::diag::Logger m_logger;
    quadrille::esc::EscManager &m_esc;
    const quadrille::esc::Tim3DshotBackend &m_backend;
    const quadrille::uart::AbsUartPort &m_reportPort;
    const quadrille::esc::MotorSequence m_sequence =
        quadrille::esc::sequenceOf(OUTPUT_NAMES, LEVEL, 0.0F);
    BenchKeys m_keys{TEST_KEYS};
    Mode m_mode{Mode::STOPPED};
    std::uint32_t m_turn{0};       ///< The turns since the start of the mode; at rest, since a key
    std::size_t m_phase{0};        ///< The phase of the sequence logged last
    std::uint32_t m_lateFrames{0}; ///< The late frames logged last
    std::uint32_t m_dmaErrors{0};  ///< The errors of the DMA logged last
    EscCounts m_countsAtKey{};     ///< The counts at the start of the test that reads the reports
    quadrille::uart::UartCounters m_portCountsAtKey{}; ///< Those of the port, at the same turn
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts. The constructors of the bench and of the manager only create loggers, which do not need
// diagManager started.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
/** @brief The one manager of the board, given for both clocks: only read, no timer runs */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
quadrille::esc::Tim3DshotBackend backend;
static_assert(0 < quadrille::esc::EscReportLine::RECEIVE_RING_SIZE &&
                  quadrille::esc::EscReportLine::RECEIVE_RING_SIZE <=
                      quadrille::uart::UsartPort::MAX_RING_SIZE,
              "the receive ring of a port is not empty, and moved by one transfer of the DMA");
std::array<std::uint8_t, quadrille::esc::EscReportLine::RECEIVE_RING_SIZE> reportReceiveRing{};
// An empty send ring: the telemetry line is only listened to.
quadrille::uart::UsartPort reportPort{quadrille::uart::UsartId::USART_2,
                                      quadrille::esc::EscReportLine::BAUD,
                                      reportReceiveRing,
                                      std::span<std::uint8_t>{}};
quadrille::esc::EscReportLine reportLine{reportPort, backend};
quadrille::esc::EscManager escManager{diagManager, backend, reportLine};
Bench bench{diagManager, escManager, backend, reportPort};
std::array<StackType_t, CHECK_STACK_DEPTH> checkStack{};
StaticTask_t checkTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief Stop here, for good: the start-up failed */
[[noreturn]] void halt()
{
    for (;;)
    {
    }
}

/** @return How many times a loop that reads the time runs in LOAD_WINDOW: less, when interrupts
 *          take a share of the processor */
std::uint32_t loopsInWindow()
{
    std::uint32_t loops = 0;
    const act::os::Clock::duration start = timeCounter.now();
    while (timeCounter.now() - start < LOAD_WINDOW)
    {
        ++loops;
    }
    return loops;
}

/** @return The most loops of LOAD_WINDOWS windows: what disturbs one only takes loops away */
std::uint32_t mostLoopsInWindow()
{
    std::uint32_t most = 0;
    for (int window = 0; window < LOAD_WINDOWS; ++window)
    {
        most = std::max(most, loopsInWindow());
    }
    return most;
}

/** @brief The task: starts the ESC, whose share of the processor it logs, then its telemetry
 *         line, then runs the bench; never returns */
[[noreturn]] void checkTask(void * /*unused*/)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    logger.warning() << "REMOVE THE PROPELLERS. Any key stops a test";
    logger.warning() << "Keys, after 1 s with none: s sequence, r rates, k stuck processor, "
                        "c climb, v reports, w sequence and reports";
    logger.warning() << "After k, the processor is stuck, no key works: cut the power of the ESC. "
                        "Only if it cannot be cut, end logs.sh, then run it again";
    logger.warning() << "With the connection lost, no key works: cut the power of the ESC first. "
                        "logs.sh may not reach the board";

    const std::uint32_t loopsBefore = mostLoopsInWindow();
    if (!escManager.init())
    {
        logger.error() << "esc-board-check: esc did not start";
        halt();
    }
    const std::uint32_t loopsAfter = mostLoopsInWindow();
    constexpr float PERCENT = 100.0F;
    logger.info() << "the frames take "
                  << PERCENT *
                         (1.0F - (static_cast<float>(loopsAfter) / static_cast<float>(loopsBefore)))
                  << " % of the processor";
    // Its failure is logged by esc: the keys that turn the motors work without it.
    static_cast<void>(escManager.startReports());

    TickType_t lastTurn = xTaskGetTickCount();
    for (;;)
    {
        vTaskDelayUntil(&lastTurn, configTICK_RATE_HZ / TURNS_PER_SECOND);
        bench.turn();
    }
}

} // namespace

int main()
{
    // The logs, then the scheduler: the ESC starts in the task, whose measure needs the interrupts,
    // masked until the scheduler runs. The counter of the time first: the logs read it.
    timeCounter.start();
    if (!diagManager.init())
    {
        halt();
    }
    xTaskCreateStatic(&checkTask,
                      "check",
                      CHECK_STACK_DEPTH,
                      nullptr,
                      CHECK_PRIORITY,
                      checkStack.data(),
                      &checkTaskBuffer);
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
