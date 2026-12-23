// motor-board-check: the four motors of the drone, turned each by its place, by a key sent through
// the probe, and watched on RTT. PROPELLERS REMOVED. `scripts/logs.sh stm32f405` shows the logs,
// and sends the key. The motors are cut from its start: nothing turns before the key. It grades
// nothing: the person at the bench looks at which motor turns, and which way, as the logs name each
// place.
//
//   s  releases the motors, for the sequence: stopped 3 s, the motor of each place alone 2 s, then
//      stopped 1 s, the four 2 s; then cuts them. The places: front right, rear left, front left,
//      rear right
//
// A motor turns at a thrust of 0.04.
//
// To stop the motors: any key, at once, Enter and `s` included; it cuts them. With the connection
// lost, no key works: cut the power of the ESC first. When the key is taken, what Ctrl-C does in
// `scripts/logs.sh`, and how a key is sent through a pipe are as at the top of esc-board-check
// (cpp/lib/esc/tests/stm32f405/main.cpp).

#include "bench_keys.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "esc/stm32f405/tim3_dshot_backend.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "motor/services/motor_manager.hpp"
#include "motor/stm32f405/drone_motor_config.hpp"
#include "motor_sequence.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <SEGGER_RTT.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace
{

using quadrille::esc::BenchKeys;
using quadrille::esc::ESC_OUTPUTS;
using quadrille::motor::MotorThrusts;

/** @brief The priority of the task: that of attitude, whose loop sends the commands in flight */
constexpr UBaseType_t CHECK_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The depth of the stack of the task, in words: 4 KB */
constexpr std::size_t CHECK_STACK_DEPTH = 1024;

/** @brief The turns of the task in a second: one each millisecond */
constexpr std::uint32_t TURNS_PER_SECOND = 1000;

/** @brief The key that starts the sequence */
constexpr std::string_view TEST_KEYS = "s";

/** @brief The places of the motors, in the logs, in the order of the sequence */
constexpr std::array<std::string_view, ESC_OUTPUTS> PLACES{
    "front right", "rear left", "front left", "rear right"};

/** @brief The thrust of a motor that turns */
constexpr float THRUST = 0.04F;

/** @return The thrusts of a phase, from its levels in the order of PLACES */
MotorThrusts thrustsOf(const std::array<float, ESC_OUTPUTS> &levels)
{
    return {.frontRight = levels[0],
            .rearLeft = levels[1],
            .frontLeft = levels[2],
            .rearRight = levels[3]};
}

/** @brief The bench: a turn each millisecond, which reads the keys, then applies the thrusts of the
 *         sequence, or none at rest, the motors cut */
class Bench
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the bench
     * @param motor What takes the thrusts, cut; must outlive the bench
     */
    Bench(quadrille::diag::DiagManager &diag, quadrille::motor::MotorManager &motor)
        : m_logger(diag.rootLogger().createSubLogger("motor-check")),
          m_motor(motor)
    {
    }

    /** @brief A turn; the first ones send stops */
    void turn()
    {
        readKeys();
        const MotorThrusts thrusts = m_isSequenceRunning ? sequence() : MotorThrusts{};
        ++m_turn;
        // The managers log what fails.
        static_cast<void>(m_motor.apply(thrusts));
    }

  private:
    /** @brief Take the keys received, and do what they ask */
    void readKeys()
    {
        for (int key = SEGGER_RTT_GetKey(); key >= 0; key = SEGGER_RTT_GetKey())
        {
            m_keys.take(static_cast<char>(key));
        }
        const BenchKeys::Answer answer = m_keys.endTurn(m_isSequenceRunning);
        switch (answer.action)
        {
            case BenchKeys::Action::STOP:
                stop();
                break;
            case BenchKeys::Action::START:
                start();
                break;
            case BenchKeys::Action::TELL_IGNORED:
                m_logger.warning() << "key ignored: s is needed alone, after 1 s with no key";
                break;
            case BenchKeys::Action::NONE:
                break;
        }
    }

    /** @brief Release the motors, and start the sequence from its first turn */
    void start()
    {
        m_motor.release();
        m_isSequenceRunning = true;
        m_turn = 0;
    }

    /** @brief End the sequence, and cut the motors: the stops leave in this turn, and motor logs
     *         the cut */
    void stop()
    {
        m_motor.cut();
        m_isSequenceRunning = false;
    }

    /** @return The thrusts of the phase that runs, logged as it starts */
    MotorThrusts sequence()
    {
        const std::size_t phase = phaseAt(m_sequence, std::chrono::milliseconds{m_turn});
        if (phase + 1 == m_sequence.size())
        {
            stop();
            return {};
        }
        if (m_turn == 0 || phase != m_phase)
        {
            m_phase = phase;
            m_logger.info() << "sequence: " << m_sequence.at(phase).name;
        }
        return thrustsOf(m_sequence.at(phase).levels);
    }

  private:
    quadrille::diag::Logger m_logger;
    quadrille::motor::MotorManager &m_motor;
    const quadrille::esc::MotorSequence m_sequence =
        quadrille::esc::sequenceOf(PLACES, THRUST, 0.0F);
    BenchKeys m_keys{TEST_KEYS};
    bool m_isSequenceRunning{false};
    std::uint32_t m_turn{0}; ///< The turns since the start of the sequence, while it runs
    std::size_t m_phase{0};  ///< The phase of the sequence logged last
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts. The constructors of the bench and of the managers only create loggers, which do not need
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
quadrille::motor::MotorManager motorManager{
    diagManager, escManager, quadrille::motor::DRONE_MOTOR_CONFIG};
Bench bench{diagManager, motorManager};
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

/** @brief The task: starts the ESC and the motors, then runs the bench; never returns */
[[noreturn]] void checkTask(void * /*unused*/)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    logger.warning() << "REMOVE THE PROPELLERS. Key, after 1 s with none: s sequence, each motor "
                        "by its place. Any key stops";
    logger.warning() << "With the connection lost, no key works: cut the power of the ESC first. "
                        "logs.sh may not reach the board";

    if (!escManager.init())
    {
        logger.error() << "motor-board-check: esc did not start";
        halt();
    }
    if (!motorManager.init())
    {
        logger.error() << "motor-board-check: motor did not start";
        halt();
    }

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
    // The logs, then the scheduler: the ESC starts in the task. The counter of the time first: the
    // logs read it.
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
