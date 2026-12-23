// esc-board-check: the four outputs of the ESC, turned by the keys sent through the probe, and
// watched on RTT. PROPELLERS REMOVED. `scripts/logs.sh stm32f405` shows the logs, and sends the
// keys. It sends stops from its start: nothing turns before a key. It grades nothing: the person at
// the bench looks at the lines, or at the motors.
//
//   s  the sequence: stopped 3 s, each output alone 2 s, then stopped 1 s, the four 2 s
//   r  the output 1 with a new command at 1 kHz for 10 s, at 100 Hz for 10 s, then none
//      for 1 s: the motor stops 30 ms after the last one, and `esc` logs the silence at
//      the next command
//   k  the output 1 for 2 s, then every interrupt masked, for good, as a processor that
//      is stuck: no frame leaves any more
//   c  each output in its turn, from 0 to 0.15 at 0.01 a second, the command logged each 0.01
//
// A motor turns at a command of 0.08 but in `c`. A key above starts its test, from its start, when
// no test runs, and only when it comes alone in its millisecond, ends of line apart: a word sent at
// once starts nothing. With no test running, an end of line does nothing; in the second after a
// stop, below, it counts as any key.
//
// To stop the motors: any key, at once, Enter and the keys above included. After a stop by a key, a
// key above is taken again only once no key at all has come for 1 s: several keys hit in a hurry,
// or one held down, turn nothing. The first one ignored is logged. A test that ends by itself asks
// for no such wait. Ctrl-C in `scripts/logs.sh` stops the motors too, by the last key it sends,
// unless the connection is lost. Once `k` has stuck the processor, no key works: cut the power of
// the ESC, or run `scripts/logs.sh` again, which resets the board. With the connection lost, no key
// works: cut the power of the ESC first. `scripts/logs.sh` may not reach the board.
//
// Through a pipe, a key is sent with no end of line after it, by `printf s` for instance: an end of
// line that comes a millisecond later stops the test that the key has started.
//
// `esc` logs that frames were lost; the check logs how many since the start, the late ones and
// those cut by an error of the DMA apart: at the end of each test, before `k` sticks the processor,
// and, when no test runs, if one of the two has changed, looked at each second. At the start,
// before the first key, the check logs the share of the processor that the frames take: how many
// times a loop runs in 20 ms before the backend is started, and after. This is the cost of the
// interrupts that send the stops, without that of the commands of a loop.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "esc/stm32f405/tim3_dshot_backend.hpp"
#include "motor_sequence.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <SEGGER_RTT.h>
#include <portmacro.h>
#include <projdefs.h>
#include <stm32f4xx.h>
#include <task.h>

#include <act_os/clock.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace
{

using quadrille::esc::ESC_OUTPUTS;
using quadrille::esc::EscCommands;

/** @brief The priority of the task: that of attitude, whose loop sends the commands in flight */
constexpr UBaseType_t CHECK_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The depth of the stack of the task, in words: 4 KB */
constexpr std::size_t CHECK_STACK_DEPTH = 1024;

/** @brief The turns of the task in a second: one each millisecond */
constexpr std::uint32_t TURNS_PER_SECOND = 1000;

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

/** @brief The turns with no key, after a stop by a key, before the key of a test is taken: 1 s */
constexpr std::uint32_t QUIET_TURNS = TURNS_PER_SECOND;

/** @brief The time the loop that measures the share of the processor runs */
constexpr act::os::Clock::duration LOAD_WINDOW = std::chrono::milliseconds{20};

/** @brief What the task sends, picked by a key */
enum class Mode : std::uint8_t
{
    STOPPED,  ///< Stops, until a key
    SEQUENCE, ///< Each output in its turn, then the four
    RATES,    ///< The output 1, with less and less commands
    STUCK,    ///< The output 1, then a processor that is stuck
    CLIMB     ///< Each output in its turn, its command climbing from 0
};

/** @brief The bench: a turn each millisecond, which reads the keys, then sends the commands of the
 *         mode they picked */
class Bench
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the bench
     * @param esc Where the commands go; must outlive the bench
     * @param backend What counts the frames lost, the backend of esc; must outlive the bench
     */
    Bench(quadrille::diag::DiagManager &diag,
          quadrille::esc::EscManager &esc,
          const quadrille::esc::Tim3DshotBackend &backend)
        : m_logger(diag.rootLogger().createSubLogger("esc-check")),
          m_esc(esc),
          m_backend(backend)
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
    /**
     * @brief Take the keys received
     *
     * While a test runs, each one stops it, the ends of line and the keys of the tests too. The key
     * of a test starts it when none runs, and when it is alone, but for the ends of line: not in a
     * word sent at once. After a stop by a key, it is ignored until no key has come for
     * QUIET_TURNS: who hits the keyboard to stop a motor must not turn another.
     */
    void readKeys()
    {
        if (m_quietTurnsLeft != 0)
        {
            --m_quietTurnsLeft;
        }
        const bool isReady = m_mode == Mode::STOPPED && m_quietTurnsLeft == 0;
        std::uint32_t keys = 0;
        Mode test = Mode::STOPPED;
        for (int key = SEGGER_RTT_GetKey(); key >= 0; key = SEGGER_RTT_GetKey())
        {
            const bool isLineEnd = key == '\r' || key == '\n';
            if (!isReady || !isLineEnd)
            {
                ++keys;
                test = ModeOf(key) != Mode::STOPPED ? ModeOf(key) : test;
            }
        }
        if (keys == 0)
        {
            return;
        }
        if (m_quietTurnsLeft != 0)
        {
            waitForQuiet(test != Mode::STOPPED);
        }
        else if (isReady && keys == 1 && test != Mode::STOPPED)
        {
            enter(test);
        }
        else
        {
            stop();
            m_quietTurnsLeft = QUIET_TURNS;
            m_isWaitLogged = false;
        }
    }

    /**
     * @brief Start again the turns with no key asked after a stop by a key, as one has come
     * @param isTestAsked Whether the key of a test has come: the first one ignored is logged
     */
    void waitForQuiet(bool isTestAsked)
    {
        m_quietTurnsLeft = QUIET_TURNS;
        if (isTestAsked && !m_isWaitLogged)
        {
            m_isWaitLogged = true;
            m_logger.warning() << "key ignored, too soon after a stop: wait 1 s with no key";
        }
    }

    /** @return The mode that a key picks: STOPPED for one that is not a command */
    static Mode ModeOf(int key)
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

    /** @brief Stop the motors, until a key; at the end of a test, log the frames lost */
    void stop()
    {
        const bool isTestOver = m_mode != Mode::STOPPED;
        enter(Mode::STOPPED);
        m_logger.info() << "stopped";
        if (isTestOver)
        {
            logLostFrames();
        }
    }

    /** @brief Log how many frames were lost since the start, by each of the two causes */
    void logLostFrames()
    {
        m_lateFrames = m_backend.lateFrames();
        m_dmaErrors = m_backend.dmaErrors();
        m_logger.info() << "lost frames since the start: " << m_lateFrames << " late, "
                        << m_dmaErrors << " cut by an error of the DMA";
    }

    /** @brief While no test runs, log the frames lost if there are new ones; looked at each second,
     *         not each turn: every frame may be lost */
    void followLostFrames()
    {
        if (m_turn % TURNS_PER_SECOND == 0 &&
            (m_backend.lateFrames() != m_lateFrames || m_backend.dmaErrors() != m_dmaErrors))
        {
            logLostFrames();
        }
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
            m_logger.info() << "stuck: every interrupt masked, for good; reset the board after";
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
    const quadrille::esc::MotorSequence m_sequence =
        quadrille::esc::sequenceOf(OUTPUT_NAMES, LEVEL, 0.0F);
    Mode m_mode{Mode::STOPPED};
    std::uint32_t m_turn{0};       ///< The turns since the start of the mode
    std::size_t m_phase{0};        ///< The phase of the sequence logged last
    std::uint32_t m_lateFrames{0}; ///< The late frames logged last
    std::uint32_t m_dmaErrors{0};  ///< The errors of the DMA logged last
    /** @brief The turns with no key left to wait for; 0 when the key of a test is taken */
    std::uint32_t m_quietTurnsLeft{0};
    bool m_isWaitLogged{false}; ///< Whether a key ignored was logged since the last stop by a key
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
quadrille::esc::EscManager escManager{diagManager, backend};
Bench bench{diagManager, escManager, backend};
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

/** @brief The task: starts the ESC, whose share of the processor it logs, then runs the bench;
 *         never returns */
[[noreturn]] void checkTask(void * /*unused*/)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    logger.warning() << "REMOVE THE PROPELLERS. Keys: s sequence, r rates, k stuck processor, "
                        "c climb. Any key stops a test: then wait 1 s";
    logger.warning()
        << "Once k has stuck the processor, no key works: cut the power of the ESC, or "
           "run logs.sh again, which resets the board";
    logger.warning() << "With the connection lost, no key works: cut the power of the ESC first. "
                        "logs.sh may not reach the board";

    const std::uint32_t loopsBefore = loopsInWindow();
    if (!escManager.init())
    {
        logger.error() << "esc-board-check: esc did not start";
        halt();
    }
    const std::uint32_t loopsAfter = loopsInWindow();
    constexpr float PERCENT = 100.0F;
    logger.info() << "the frames take "
                  << PERCENT *
                         (1.0F - (static_cast<float>(loopsAfter) / static_cast<float>(loopsBefore)))
                  << " % of the processor";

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
