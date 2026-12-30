// rc-board-check: rc of the flight controller board, run alone on the iBUS receiver of UART4 (PA1
// RX) and watched on RTT. It logs each change of state of the link (receiving, lost), two values
// lines every 35 valid frames (about 4 times a second: the 14 channels in microseconds, then the
// four sticks and the arm switch; one line would be over diag::LINE_SIZE, and cut), and two counts
// lines every second, whatever the state of the link, for the same reason: the first gives the
// valid frames a second, the longest gap between two valid frames on the system clock, and the
// stack left free in the object of rc at its last data, over the span since the lines before; the
// second gives the counters of the backend since the power-up. With no valid frame, the second
// line still shows what reaches the line: a receiver not set to iBUS, a wire on the wrong pin, or
// frames that all fail their checksum show as skipped bytes, line errors, overruns or dropped
// frames.
// Move the sticks and the arm switch to see the values follow; switch the transmitter off to see
// the link lost after 200 ms, then on to see it receive again. The frames a second read about 140
// (one frame every 7 ms) and the longest gap about 7 ms; dropped frames, skipped bytes, overruns,
// line errors and laps of the ring should stay at 0, else the wiring or the receiver is at fault.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/models/rc_sticks.hpp"
#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/ibus_backend.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_event.hpp"
#include "rc/types/rc_state.hpp"
#include "silent_telemetry.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/stm32f405/usart_port.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace
{

using quadrille::rc::RcState;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of rc: the one the task of rc had, of baro, just below imu */
constexpr UBaseType_t RC_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the object of rc, in bytes: 4 KB, as the task of rc had before
 *         it; the object used at most 364 words on the bench (660 free, 258 s, 2026-12-21), with
 *         this listener formatting its values in it; kept so because the listener of the flight
 *         runs in it too. The counts lines log what is left */
constexpr std::size_t RC_STACK_BYTES = 4096;

/** @brief The depth of the stack of the task of the counts lines, in words: 4 KB */
constexpr std::size_t COUNTS_STACK_DEPTH = 1024;

/** @brief The priority of the task of the counts lines: below the object of rc */
constexpr UBaseType_t COUNTS_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The stack free in the object of rc before its first data: none measured */
constexpr std::uint32_t NO_STACK_MEASURED = 0;

/** @brief The valid frames between two logs of the values: about 4 a second */
constexpr std::uint32_t VALUES_EVERY = 35;

/** @brief The time between two pairs of counts lines, in milliseconds */
constexpr std::uint32_t COUNTS_PERIOD_MS = 1000;

/**
 * @brief The listener of rc, and its counts lines
 *
 * In the thread of the object of rc, onRcSwitches() logs the changes of state and, every
 * VALUES_EVERY valid frames counted from the last RECEIVING, the values; it counts the valid frames
 * and the longest gap between two of them, and keeps the stack left free in that thread. In the
 * task of the counts lines, logCounts() logs them. The two share the counts of the span through
 * atomics only.
 */
class RcCheckListener final : public quadrille::rc::AbsRcListener
{
  public:
    /**
     * @brief Constructor
     * @param clock The timer manager of the system clock, for the gaps; must outlive the listener
     * @param diag The logs; must outlive the listener
     * @param backend The backend of rc, for its counters; must outlive the listener
     */
    RcCheckListener(const act::timer::AbsTimerManager &clock,
                    quadrille::diag::DiagManager &diag,
                    const quadrille::rc::AbsRcBackend &backend)
        : m_clock(clock),
          m_logger(diag.rootLogger().createSubLogger("rc-check")),
          m_backend(backend)
    {
    }

    void onRcSticks(const quadrille::rc::RcSticksData &data) override
    {
        m_sticks = data;
    }

    void onRcSwitches(const quadrille::rc::RcSwitchesData &data) override
    {
        m_stackFree.store(static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr)));
        if (!m_state.has_value() || *m_state != data.state)
        {
            m_state = data.state;
            m_logger.info() << "rc: " << quadrille::rc::rcStateName(data.state);
            if (data.state == RcState::RECEIVING)
            {
                // The values lines are counted from here, and no gap is measured across the time
                // the link was lost.
                m_frames = 0;
                m_lastFrame.reset();
            }
        }
        if (data.state != RcState::RECEIVING || !data.switches.has_value())
        {
            return;
        }
        // The system time of the call, never the logical time of the frame (CPP-22).
        const act::os::Clock::time_point now = m_clock.now();
        if (m_lastFrame.has_value())
        {
            const auto gap =
                std::chrono::duration_cast<std::chrono::microseconds>(now - *m_lastFrame);
            keepLongestGap(static_cast<std::uint32_t>(gap.count()));
        }
        m_lastFrame = now;
        ++m_frames;
        ++m_framesInSpan;
        if (m_frames % VALUES_EVERY == 0)
        {
            logValues(*data.switches);
        }
    }

    /**
     * @brief Log the two counts lines, over the span since the last call, and start the next span
     * @note In the task of the counts lines, while the object of rc tells its frames.
     * @param span The time since the last call, or since rc started, on the system clock
     */
    void logCounts(std::chrono::duration<float> span)
    {
        // Each count of the span is taken on its own: a frame that comes between the two may
        // count in this span, and its gap in the next.
        const std::uint32_t frames = m_framesInSpan.exchange(0);
        const std::uint32_t longestGap = m_longestGap.exchange(0);
        const float rate = span.count() > 0.0F ? static_cast<float>(frames) / span.count() : 0.0F;
        // Read from this task, not from the thread of rc as AbsRcBackend::counters() asks: a data
        // race in the terms of C++, accepted in a check. The counters of the port are read under
        // its critical section; those of the backend and of its decoder are words of 32 bits that
        // only the thread of rc writes, each read whole by the Cortex-M4, and a count one frame
        // behind another does not matter in a line read by a person.
        const quadrille::rc::RcBackendCounters counters = m_backend.counters();
        // Two lines: one would be over diag::LINE_SIZE, and cut.
        m_logger.info() << "rc: " << rate << " frames/s, " << counters.validFrames
                        << " valid, longest gap " << longestGap << " us, " << m_stackFree.load()
                        << " words of stack free";
        m_logger.info() << "rc: " << counters.droppedFrames << " dropped, " << counters.skippedBytes
                        << " skipped bytes, " << counters.overruns << " overruns, "
                        << counters.lineErrors << " line errors, " << counters.laps
                        << " laps of the ring";
    }

  private:
    /** @brief Keep a gap when it is the longest of the span, in the thread of rc */
    void keepLongestGap(std::uint32_t gap)
    {
        // Compared and set at once: the task of the counts lines may start the next span in
        // between.
        std::uint32_t longest = m_longestGap.load();
        while (gap > longest && !m_longestGap.compare_exchange_weak(longest, gap))
        {
        }
    }

    /** @brief Log the 14 channels of a frame, then, on a line of their own, its sticks and its
     *         two switches: together they are over diag::LINE_SIZE */
    void logValues(const quadrille::rc::RcSwitches &switches)
    {
        {
            auto line = m_logger.info();
            line << "rc: channels";
            for (const std::uint16_t channel : m_sticks.channels)
            {
                line << " " << channel;
            }
        } // the line is written here
        const quadrille::rc::RcSticks &sticks = m_sticks.sticks;
        m_logger.info() << "rc: roll " << sticks.roll << " pitch " << sticks.pitch << " yaw "
                        << sticks.yaw << " throttle " << sticks.throttle << ", "
                        << (switches.armed ? "armed" : "disarmed") << ", "
                        << (switches.angle ? "angle" : "acro");
    }

    const act::timer::AbsTimerManager &m_clock;
    quadrille::diag::Logger m_logger;
    const quadrille::rc::AbsRcBackend &m_backend;

    // In the thread of rc only.
    quadrille::rc::RcSticksData m_sticks; ///< Those of the frame whose switches come next
    std::optional<RcState> m_state;
    std::uint32_t m_frames{0}; ///< The valid frames since RECEIVING
    /** @brief The time of the last valid frame since RECEIVING */
    std::optional<act::os::Clock::time_point> m_lastFrame;

    // Shared by the two.
    std::atomic<std::uint32_t> m_framesInSpan{0}; ///< The valid frames since the last counts lines
    std::atomic<std::uint32_t> m_longestGap{0};   ///< In microseconds, since the last counts lines
    /** @brief The stack left free in the thread of rc, in words, at its last data */
    std::atomic<std::uint32_t> m_stackFree{NO_STACK_MEASURED};
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by main(). The listener and rcManager are made before the init() of
// diagManager: their constructors only create loggers, a timer and a group of telemetry, which do
// not need it started.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the board, given for both clocks */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
static_assert(0 < quadrille::rc::IbusBackend::RECEIVE_RING_SIZE &&
                  quadrille::rc::IbusBackend::RECEIVE_RING_SIZE <=
                      quadrille::uart::UsartPort::MAX_RING_SIZE,
              "the receive ring of a port is not empty, and moved by one transfer of the DMA");
std::array<std::uint8_t, quadrille::rc::IbusBackend::RECEIVE_RING_SIZE> receiveRing{};
// An empty send ring: the receiver is only listened to.
quadrille::uart::UsartPort port{quadrille::uart::UsartId::UART_4,
                                quadrille::rc::IbusBackend::BAUD,
                                receiveRing,
                                std::span<std::uint8_t>{}};
quadrille::rc::IbusBackend ibus{port};
act::ao::ActiveObject<quadrille::rc::RcEvent, quadrille::rc::RcManager::QUEUE_CAPACITY> rcEvents;
act::os::ThreadStack<RC_STACK_BYTES> rcStack;
RcCheckListener rcListener{timers, diagManager, ibus};
std::array<quadrille::rc::AbsRcListener *, 1> rcListeners{&rcListener};
/** @brief rc is given its node; nothing is sent */
quadrille::telemetry::SilentTelemetry silentTelemetry{diagManager};
quadrille::rc::RcManager rcManager{
    clocks, diagManager, silentTelemetry.root(), rcEvents, ibus, rcListeners};
std::array<StackType_t, COUNTS_STACK_DEPTH> countsStack{};
StaticTask_t countsTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The task of the counts lines: logs them every COUNTS_PERIOD_MS, whatever the state of the
 *         link; never returns */
[[noreturn]] void logCountsForEver(void * /*unused*/)
{
    act::os::Clock::time_point spanStart = timers.now();
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(COUNTS_PERIOD_MS));
        const act::os::Clock::time_point now = timers.now();
        rcListener.logCounts(now - spanStart);
        spanStart = now;
    }
}

/** @brief Stop here, for good: the start-up failed */
[[noreturn]] void halt()
{
    for (;;)
    {
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Then the object of rc, the timers, the task of the counts lines, and the scheduler
    // last: a static active object is started before the scheduler, which leaves the interrupts
    // masked until then.
    // The counter of the time first, which the timers would start only later: the logs read it
    // from the first one.
    timeCounter.start();
    if (!diagManager.init())
    {
        halt();
    }
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    if (!rcManager.init())
    {
        logger.error() << "rc-board-check: rc did not start";
        halt();
    }
    rcEvents.start(rcManager, {.name = "rc", .priority = RC_PRIORITY, .stack = rcStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    xTaskCreateStatic(&logCountsForEver,
                      "counts",
                      COUNTS_STACK_DEPTH,
                      nullptr,
                      COUNTS_PRIORITY,
                      countsStack.data(),
                      &countsTaskBuffer);
    logger.info() << "rc-board-check started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
