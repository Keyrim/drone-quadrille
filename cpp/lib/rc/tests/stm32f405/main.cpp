// rc-board-check: rc of the flight controller board, run alone on the iBUS receiver of UART4 (PA1
// RX) and watched on RTT. It logs each change of state of the link (receiving, lost), a values line
// every 35 frames (about 4 a second: the 14 channels in microseconds, the four sticks, the arm
// switch), and a counts line every 140 frames (about a second: the frames a second, the counters
// of the backend since the power-up, the longest gap between two valid frames on the system clock,
// the stack left free in the task of rc), each counts line over the span since the one before.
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
#include <task.h>

#include <algorithm>
#include <array>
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

/** @brief The valid frames between two values lines: about 4 a second */
constexpr std::uint32_t VALUES_EVERY = 35;

/** @brief The valid frames between two counts lines: about 1 a second */
constexpr std::uint32_t COUNTS_EVERY = 140;

/**
 * @brief The listener of rc: logs, in the task of rc, the changes of state, every VALUES_EVERY
 *        frames the values, and every COUNTS_EVERY frames the counts, counted from the last
 *        RECEIVING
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
                // The counts are made from here: not across the time the link was lost.
                m_frames = 0;
                m_framesInSpan = 0;
                m_longestGap = 0;
                m_lastFrame.reset();
                m_spanStart = m_time.now<quadrille::time::SystemClock>();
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
            m_longestGap = std::max(m_longestGap, static_cast<std::uint32_t>(gap.count()));
        }
        m_lastFrame = now;
        ++m_frames;
        ++m_framesInSpan;
        if (m_frames % VALUES_EVERY == 0)
        {
            logValues(data, *data.commands);
        }
        if (m_frames % COUNTS_EVERY == 0)
        {
            logCounts(now);
        }
    }

  private:
    /** @brief Log the 14 channels of a frame, then its sticks and arm switch (its commands) */
    void logValues(const RcData &data, const quadrille::rc::RcCommands &commands)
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
        line << ", roll " << commands.roll << " pitch " << commands.pitch << " yaw " << commands.yaw
             << " throttle " << commands.throttle << ", "
             << (commands.armed ? "armed" : "disarmed");
    }

    /** @brief Log, over the span since the last such line (or since RECEIVING), the frames a
     *         second, the counters of the backend since the power-up and the longest gap between
     *         two valid frames; then the stack left free in the task of rc. Starts the next span.
     */
    void logCounts(quadrille::time::TimePoint<quadrille::time::SystemClock> now)
    {
        const std::chrono::duration<float> elapsed =
            std::chrono::duration_cast<std::chrono::duration<float>>(now - m_spanStart);
        const float rate =
            elapsed.count() > 0.0F ? static_cast<float>(m_framesInSpan) / elapsed.count() : 0.0F;
        const quadrille::rc::RcBackendCounters counters = m_backend.counters();
        m_logger.info() << "rc: " << rate << " frames/s, " << counters.validFrames << " valid, "
                        << counters.droppedFrames << " dropped, " << counters.skippedBytes
                        << " skipped bytes, " << counters.overruns << " overruns, "
                        << counters.lineErrors << " line errors, longest gap " << m_longestGap
                        << " us, " << m_worker.minimumFreeStackWords() << " words of stack free";
        m_spanStart = now;
        m_framesInSpan = 0;
        m_longestGap = 0;
    }

    const quadrille::time::TimeManager &m_time;
    quadrille::diag::Logger m_logger;
    const quadrille::worker::FreeRtosWorker &m_worker;
    const quadrille::rc::AbsRcBackend &m_backend;
    std::optional<RcState> m_state;
    std::uint32_t m_frames{0};       ///< The valid frames since RECEIVING
    std::uint32_t m_framesInSpan{0}; ///< The valid frames since the last counts line
    std::uint32_t m_longestGap{0};   ///< In microseconds
    std::optional<quadrille::time::TimePoint<quadrille::time::SystemClock>> m_lastFrame;
    quadrille::time::TimePoint<quadrille::time::SystemClock> m_spanStart;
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

/** @brief Start rc, once the scheduler runs: its task is made, and its backend started */
void startRc()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    if (!rcManager.init())
    {
        logger.error() << "rc-board-check: rc did not start";
        return;
    }
    logger.info() << "rc-board-check started";
}

/** @brief The start-up task: starts rc, then blocks for ever, while its task runs */
void startTask(void * /*unused*/)
{
    startRc();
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
