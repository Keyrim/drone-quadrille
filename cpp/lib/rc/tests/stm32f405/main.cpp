// rc-board-check: rc of the flight controller board, run alone on the iBUS receiver of UART4 (PA1
// RX) and watched on RTT. It logs each change of state of the link (receiving, lost), two values
// lines every 35 valid frames (about 4 times a second: the 14 channels in microseconds, then the
// four sticks and the arm switch; one line would be over diag::LINE_SIZE, and cut), and a counts
// line every second, whatever the state of the link (the valid frames a second, the counters of the
// backend since the power-up, the longest gap between two valid frames on the system clock, the
// stack left free in the task of rc), each counts line over the span since the one before. With no
// valid frame, the counts line still shows what reaches the line: a receiver not set to iBUS, a
// wire on the wrong pin, or frames that all fail their checksum show as skipped bytes, line errors,
// overruns or dropped frames.
// Move the sticks and the arm switch to see the values follow; switch the transmitter off to see
// the link lost after 200 ms, then on to see it receive again. The frames a second read about 140
// (one frame every 7 ms) and the longest gap about 7 ms; dropped frames, skipped bytes, overruns
// and line errors should stay at 0, else the wiring or the receiver is at fault.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/ibus_backend.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/stm32f405/rc_task.hpp"
#include "rc/types/rc_state.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/types/clocks.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/stm32f405/usart_port.hpp"
#include "worker/stm32f405/freertos_worker.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace
{

using quadrille::rc::RcData;
using quadrille::rc::RcState;

/** @brief The depth of the stack of the start-up task, in words: 4 KB */
constexpr std::size_t START_STACK_DEPTH = 1024;

/** @brief The priority of the start-up task: below the task of rc, which may run its first turn
 *         while the task starts it */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The valid frames between two logs of the values: about 4 a second */
constexpr std::uint32_t VALUES_EVERY = 35;

/** @brief The time between two counts lines, in milliseconds */
constexpr std::uint32_t COUNTS_PERIOD_MS = 1000;

/**
 * @brief The listener of rc, and its counts line
 *
 * In the task of rc, onRcData() logs the changes of state and, every VALUES_EVERY valid frames
 * counted from the last RECEIVING, the values; it counts the valid frames and the longest gap
 * between two of them. In the start-up task, logCounts() logs the counts line. The two tasks share
 * the counts of the span through atomics only.
 */
class RcCheckListener final : public quadrille::rc::AbsRcListener
{
  public:
    /**
     * @brief Constructor
     * @param time The time, for the clock of the rate and the gaps; must outlive the listener
     * @param diag The logs; must outlive the listener
     * @param worker The worker of rc, for its stack; must outlive the listener
     * @param backend The backend of rc, for its counters; must outlive the listener
     */
    RcCheckListener(const quadrille::time::TimeManager &time,
                    quadrille::diag::DiagManager &diag,
                    const quadrille::worker::FreeRtosWorker &worker,
                    const quadrille::rc::AbsRcBackend &backend)
        : m_time(time),
          m_logger(diag.rootLogger().createSubLogger("rc-check")),
          m_worker(worker),
          m_backend(backend)
    {
    }

    void onRcData(const RcData &data) override
    {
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
        if (data.state != RcState::RECEIVING || !data.commands.has_value())
        {
            return;
        }
        // The system time of the call, never the logical time of the frame (CPP-22).
        const auto now = m_time.now<quadrille::time::SystemClock>();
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
            logValues(data, *data.commands);
        }
    }

    /**
     * @brief Log the counts line, over the span since the last call, and start the next span
     * @note In the start-up task, while the task of rc runs onRcData().
     * @param span The time since the last call, or since rc started, on the system clock
     */
    void logCounts(std::chrono::duration<float> span)
    {
        // Each count of the span is taken on its own: a frame that comes between the two may
        // count in this span, and its gap in the next.
        const std::uint32_t frames = m_framesInSpan.exchange(0);
        const std::uint32_t longestGap = m_longestGap.exchange(0);
        const float rate = span.count() > 0.0F ? static_cast<float>(frames) / span.count() : 0.0F;
        // Read from this task, not from the task of rc as AbsRcBackend::counters() asks: a data
        // race in the terms of C++, accepted in a check. The counters of the port are read under
        // its critical section; those of the backend and of its decoder are words of 32 bits that
        // only the task of rc writes, each read whole by the Cortex-M4, and a count one frame
        // behind another does not matter in a line read by a person.
        const quadrille::rc::RcBackendCounters counters = m_backend.counters();
        m_logger.info() << "rc: " << rate << " frames/s, " << counters.validFrames << " valid, "
                        << counters.droppedFrames << " dropped, " << counters.skippedBytes
                        << " skipped bytes, " << counters.overruns << " overruns, "
                        << counters.lineErrors << " line errors, longest gap " << longestGap
                        << " us, " << m_worker.minimumFreeStackWords() << " words of stack free";
    }

  private:
    /** @brief Keep a gap when it is the longest of the span, in the task of rc */
    void keepLongestGap(std::uint32_t gap)
    {
        // Compared and set at once: the start-up task may start the next span in between.
        std::uint32_t longest = m_longestGap.load();
        while (gap > longest && !m_longestGap.compare_exchange_weak(longest, gap))
        {
        }
    }

    /** @brief Log the 14 channels of a frame, then, on a line of their own, its sticks and arm
     *         switch (its commands): together they are over diag::LINE_SIZE */
    void logValues(const RcData &data, const quadrille::rc::RcCommands &commands)
    {
        {
            auto line = m_logger.info();
            line << "rc: channels";
            if (data.channels.has_value())
            {
                for (const std::uint16_t channel : *data.channels)
                {
                    line << " " << channel;
                }
            }
            else
            {
                line << " none"; // not expected: a frame gives its channels with its commands
            }
        } // the line is written here
        m_logger.info() << "rc: roll " << commands.roll << " pitch " << commands.pitch << " yaw "
                        << commands.yaw << " throttle " << commands.throttle << ", "
                        << (commands.armed ? "armed" : "disarmed");
    }

    const quadrille::time::TimeManager &m_time;
    quadrille::diag::Logger m_logger;
    const quadrille::worker::FreeRtosWorker &m_worker;
    const quadrille::rc::AbsRcBackend &m_backend;

    // In the task of rc only.
    std::optional<RcState> m_state;
    std::uint32_t m_frames{0}; ///< The valid frames since RECEIVING
    /** @brief The time of the last valid frame since RECEIVING */
    std::optional<quadrille::time::TimePoint<quadrille::time::SystemClock>> m_lastFrame;

    // Shared by the two tasks.
    std::atomic<std::uint32_t> m_framesInSpan{0}; ///< The valid frames since the last counts line
    std::atomic<std::uint32_t> m_longestGap{0};   ///< In microseconds, since the last counts line
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts, and started by the start-up task once it runs. The listener and the manager are made
// before the init() of timeManager and diagManager, in main(): their constructors only create a
// logger and countdowns, which need neither manager started.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemClockDriver{timeCounter,
                                                       quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalClockDriver{timeCounter,
                                                        quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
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
std::array<StackType_t, quadrille::rc::RC_STACK_DEPTH> rcStack{};
quadrille::worker::FreeRtosWorker rcWorker{"rc", quadrille::rc::RC_TASK_PRIORITY, rcStack};
RcCheckListener rcListener{timeManager, diagManager, rcWorker, ibus};
std::array<quadrille::rc::AbsRcListener *, 1> rcListeners{&rcListener};
quadrille::rc::RcManager rcManager{timeManager, diagManager, rcWorker, ibus, rcListeners};
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief Log the counts line every COUNTS_PERIOD_MS, whatever the state of the link; never
 *         returns */
[[noreturn]] void logCountsForEver()
{
    auto spanStart = timeManager.now<quadrille::time::SystemClock>();
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(COUNTS_PERIOD_MS));
        const auto now = timeManager.now<quadrille::time::SystemClock>();
        rcListener.logCounts(now - spanStart);
        spanStart = now;
    }
}

/** @brief The start-up task: starts rc, once the scheduler runs, then logs the counts line while
 *         the task of rc runs; blocks for ever when rc does not start */
void startTask(void * /*unused*/)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    if (rcManager.init())
    {
        logger.info() << "rc-board-check started";
        logCountsForEver();
    }
    logger.error() << "rc-board-check: rc did not start";
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). rc is started by the start-up task.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    xTaskCreateStatic(&startTask,
                      "start",
                      START_STACK_DEPTH,
                      nullptr,
                      START_PRIORITY,
                      startStack.data(),
                      &startTaskBuffer);
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    for (;;)
    {
    }
}
