#include "rc/services/rc_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/types/rc_state.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"
#include "worker/services/abs_worker.hpp"

#include <atomic>
#include <chrono>
#include <span>

namespace quadrille::rc
{

namespace
{

    /**
     * @brief Take the event of a countdown
     * @note A countdown stopped or started again may still make the call it had begun
     *       (docs/architecture/components/time.md#risks): an event posted while the countdown
     *       runs again is from a start before, and is ignored.
     * @param due The event, cleared
     * @param countdown Its countdown
     * @return Whether the event was posted, and by the countdown that ran last
     */
    bool takeCountdown(std::atomic<bool> &due, const time::Timeout &countdown)
    {
        return due.exchange(false, std::memory_order_acquire) && !countdown.isRunning();
    }

} // namespace

RcManager::RcManager(time::TimeManager &time,
                     diag::DiagManager &diag,
                     worker::AbsWorker &worker,
                     AbsRcBackend &backend,
                     std::span<AbsRcListener *const> listeners)
    : m_time(time),
      m_logger(diag.createLogger("rc")),
      m_worker(worker),
      m_backend(backend),
      m_listeners(listeners),
      m_lossTimeout(time.createTimeout<time::SystemClock, &RcManager::postLossTimeout>(*this))
{
}

bool RcManager::init()
{
    if (m_worker.start(*this) != worker::AbsWorker::StartResult::OK)
    {
        m_logger.error() << "not started: no task";
        return false;
    }
    if (m_backend.start(*this) != AbsRcBackend::StartResult::OK)
    {
        m_logger.error() << "not started: no line";
        return false;
    }
    return true;
}

void RcManager::onReceivedFromInterrupt()
{
    m_receivedDue.store(true, std::memory_order_release);
    m_worker.wakeUpFromInterrupt();
}

void RcManager::onWakeUp()
{
    // The frames first: a frame taken now keeps the link up, and starts the countdown again, so
    // that its end, taken next, is ignored.
    takeFrames();
    takeLossTimeout();
}

void RcManager::postLossTimeout()
{
    m_lossDue.store(true, std::memory_order_release);
    m_worker.wakeUp();
}

void RcManager::takeFrames()
{
    if (m_receivedDue.exchange(false, std::memory_order_acquire))
    {
        m_backend.take();
    }
}

void RcManager::takeLossTimeout()
{
    if (!takeCountdown(m_lossDue, m_lossTimeout) || m_state != RcState::RECEIVING)
    {
        return;
    }
    const auto silence = std::chrono::duration_cast<std::chrono::milliseconds>(
        m_time.now<time::SystemClock>() - m_lastFrame);
    m_logger.warning() << "lost: no valid frame for " << silence.count() << " ms, "
                       << m_droppedSinceFrame << " frames dropped since";
    change(RcState::LOST);
}

void RcManager::onFrame(const RcChannels &channels)
{
    m_lastFrame = m_time.now<time::SystemClock>();
    m_droppedSinceFrame = 0;
    m_lossTimeout.start(LOSS_TIMEOUT);
    if (m_state != RcState::RECEIVING)
    {
        if (m_state == RcState::LOST)
        {
            m_logger.info() << "receiving again";
        }
        else
        {
            m_logger.info() << "receiving";
        }
        m_dropLogged = false;
        change(RcState::RECEIVING);
    }
    tell({.state = RcState::RECEIVING,
          .time = m_time.now<time::LogicalClock>(),
          .commands = scaling::commandsOf(channels),
          .channels = channels});
}

void RcManager::onFrameDropped()
{
    ++m_droppedSinceFrame;
    if (!m_dropLogged)
    {
        // At the rate of the frames, a noisy line would flood the link of the logs: only the
        // first frame dropped since RECEIVING is logged; the others are counted by the backend.
        m_dropLogged = true;
        m_logger.warning() << "frame dropped: wrong checksum; the next ones are not logged";
    }
}

void RcManager::change(RcState state)
{
    m_state = state;
    tell(
        {.state = state, .time = m_time.now<time::LogicalClock>(), .commands = {}, .channels = {}});
}

void RcManager::tell(const RcData &data)
{
    for (AbsRcListener *const listener : m_listeners)
    {
        listener->onRcData(data);
    }
}

} // namespace quadrille::rc
