#pragma once

#include "diag/services/logger.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/types/rc_state.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"
#include "worker/services/abs_worker_listener.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>
#include <cstdint>
#include <span>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::worker
{
class AbsWorker;
} // namespace quadrille::worker

namespace quadrille::rc
{

class AbsRcBackend;
class AbsRcListener;

/**
 * @brief The radio: a backend started, its frames taken in the task of a worker, the state of the
 *        link kept (STARTING, RECEIVING, LOST), its data told to the listeners
 * @note The interrupt of the backend and the countdown of the loss only post their event and wake
 *       the task up; the task takes the frames first, then the end of the countdown. The
 *       listeners are called from that task only.
 */
class RcManager : public act::foundation::AbsManager,
                  private AbsRcBackendListener,
                  private worker::AbsWorkerListener
{
  public:
    /**
     * @brief Constructor
     * @param time The time: its logical clock times the data, its system clock the loss; must
     *        outlive the manager
     * @param diag The logs; must outlive the manager
     * @param worker The task that runs the radio; must outlive the manager
     * @param backend The source of the frames; must outlive the manager
     * @param listeners Called in their order; the span and the listeners must outlive the manager
     */
    RcManager(time::TimeManager &time,
              diag::DiagManager &diag,
              worker::AbsWorker &worker,
              AbsRcBackend &backend,
              std::span<AbsRcListener *const> listeners);

    /** @brief Nothing special */
    ~RcManager() override = default;

  public:
    /**
     * @brief Start the worker, then the backend
     * @note Called once. The state stays STARTING until the first valid frame: a radio that is
     *       off from the power-up is not lost, and logs nothing.
     * @return false when the worker or the backend did not start, the reason logged; else true
     */
    bool init() override;

  private:
    /** @brief From the interrupt of the backend: post that bytes came, wake the task */
    void onReceivedFromInterrupt() override;

    /** @brief In the task, from take(): a valid frame; the link is up, the countdown starts again
     */
    void onFrame(const RcChannels &channels) override;

    /** @brief In the task, from take(): a frame dropped; counted, the first one logged */
    void onFrameDropped() override;

    /** @brief In the task: take the frames, then the end of the countdown */
    void onWakeUp() override;

    /** @brief Called by the countdown: post that no valid frame came for the loss timeout */
    void postLossTimeout();

    /** @brief Take the frames of the backend, if bytes came */
    void takeFrames();

    /** @brief Lose the link, if the countdown ended and runs no more */
    void takeLossTimeout();

    /**
     * @brief Change the state: log it, tell the listeners with no commands and no channels
     * @param state The new state
     */
    void change(RcState state);

    /**
     * @brief Tell every listener, in order
     * @param data The data
     */
    void tell(const RcData &data);

  private:
    const time::TimeManager &m_time;
    diag::Logger m_logger;
    worker::AbsWorker &m_worker;
    AbsRcBackend &m_backend;
    std::span<AbsRcListener *const> m_listeners;
    time::Timeout m_lossTimeout; ///< LOSS_TIMEOUT, on the system clock

    /** @brief Bytes came: set by the interrupt, taken by the task */
    std::atomic<bool> m_receivedDue{false};
    /** @brief The countdown ended: set by the countdown, taken by the task */
    std::atomic<bool> m_lossDue{false};

    RcState m_state{RcState::STARTING}; ///< The state last told to the listeners
    /** @brief The system time of the last valid frame; for the log of the loss */
    time::TimePoint<time::SystemClock> m_lastFrame;
    /** @brief The frames dropped since the last valid frame */
    std::uint32_t m_droppedSinceFrame{0};
    /** @brief Whether a dropped frame was logged since RECEIVING was reached */
    bool m_dropLogged{false};
};

} // namespace quadrille::rc
