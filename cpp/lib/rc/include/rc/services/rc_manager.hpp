#pragma once

#include "diag/services/logger.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/types/rc_event.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <variant>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::rc
{

class AbsRcBackend;
class AbsRcListener;
struct RcSticksData;
struct RcSwitchesData;

/**
 * @brief The radio: a backend started, its frames taken in the thread of an active object, the
 *        state of the link kept (STARTING, RECEIVING, LOST), its data told to the listeners, its
 *        commands published
 * @note The handler of an active object it is given: the interrupt of the backend and the call of
 *       the timer of the loss only post an event to it; its thread takes the frames, and the end of
 *       the timer, in the order they came, but for an end of the timer, which takes the frames
 *       that came first. The listeners are called from that thread only.
 * @note Under the node `rc` of telemetry, the group `commands` (143 Hz), channels `roll`, `pitch`,
 *       `yaw`, `throttle`, `armed` and `angle` (1 or 0), carries the commands of each valid frame,
 *       at its time, published just after the listeners are told. A change of state publishes
 *       nothing.
 */
class RcManager : public act::foundation::AbsManager,
                  public act::ao::AbsActiveObjectHandler<RcEvent>,
                  private AbsRcBackendListener
{
  public:
    /** @brief The events the object of rc holds: two of each kind, the call of a timer started
     *         again since and the current one, and the bytes that came, one at most waiting, while
     *         the handler keeps up within LOSS_TIMEOUT; a program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<RcEvent>;
    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<RcEvent> + 1);

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the logical clock times the data, the system clock the
     *        loss; each must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `rc` is made under, before the first
     *        configuration of telemetry is applied, else its group is refused; its tree must
     *        outlive the manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param backend The source of the frames; must outlive the manager
     * @param listeners Called in their order; the span and the listeners must outlive the manager
     */
    RcManager(time::Clocks clocks,
              diag::DiagManager &diag,
              telemetry::TelemetryNode &parent,
              act::ao::AbsActiveObject<RcEvent> &events,
              AbsRcBackend &backend,
              std::span<AbsRcListener *const> listeners);

    /** @brief Nothing special */
    ~RcManager() override = default;

    RcManager(const RcManager &) = delete;
    RcManager(RcManager &&) = delete;
    RcManager &operator=(const RcManager &) = delete;
    RcManager &operator=(RcManager &&) = delete;

  public:
    /**
     * @brief Start the backend
     * @note Called once, before the object starts. The state stays STARTING until the first valid
     *       frame: a radio that is off from the power-up is not lost, and logs nothing.
     * @return false when the backend did not start, the reason logged; else true
     */
    bool init() override;

    /**
     * @brief Handle an event, in the thread of the object, in the order they came
     * @note A call of the timer of the loss started again since is dropped.
     * @param event The event
     */
    void handle(const RcEvent &event) override;

  private:
    /** @brief From the interrupt of the backend: post that bytes came, unless that waits already
     */
    void onReceivedFromInterrupt() override;

    /** @brief In the thread, from take(): a valid frame; the link is up, the timer of the loss
     *         starts again */
    void onFrame(const RcChannels &channels) override;

    /** @brief In the thread, from take(): a frame dropped; counted, the first one logged */
    void onFrameDropped() override;

    /** @brief In the thread, from take(): the next frames are of another radio; the link of the one
     *         before is lost at once, if it was RECEIVING */
    void onSourceChanged() override;

    /**
     * @brief Post an event that must not be lost: a refusal is an assertion, as the capacity holds
     *        every event that can wait
     * @param event The event
     */
    void post(const RcEvent &event);

    /**
     * @brief Take the frames of the backend; the next bytes are posted from now on
     * @param received The bytes that came
     */
    void take(const RcReceived &received);

    /**
     * @brief Take the frames that came first, then lose the link, unless the timer was started
     *        again or stopped since, or the link is not RECEIVING
     * @param timeout The call of the timer, with the number of its start
     */
    void take(const RcLossTimeout &timeout);

    /**
     * @brief Change the state, and tell the listeners, with no switches
     * @param state The new state
     */
    void change(RcState state);

    /**
     * @brief Tell every listener the sticks of a frame, in order
     * @param data The sticks
     */
    void tell(const RcSticksData &data);

    /**
     * @brief Tell every listener the switches of a frame, or a new state, in order
     * @param data The switches, or the state with none
     */
    void tell(const RcSwitchesData &data);

  private:
    time::Clocks m_clocks;
    diag::Logger m_logger;
    act::ao::AbsActiveObject<RcEvent> &m_events;
    AbsRcBackend &m_backend;
    std::span<AbsRcListener *const> m_listeners;

    telemetry::TelemetryNode m_node;      ///< `rc`, above the group
    telemetry::TelemetryGroup m_commands; ///< The commands of the pilot

    /** @brief Whether bytes that came wait in the queue: set by the interrupt, cleared when they
     *         are taken or the post is refused */
    std::atomic<bool> m_receivedWaits{false};

    RcState m_state{RcState::STARTING}; ///< The state last told to the listeners
    /** @brief The system time of the last valid frame; for the log of the loss */
    act::os::Clock::time_point m_lastFrame;
    /** @brief The frames dropped since the last valid frame */
    std::uint32_t m_droppedSinceFrame{0};
    /** @brief Whether a dropped frame was logged since RECEIVING was reached */
    bool m_dropLogged{false};

    // The timer last: destroyed first, waiting for its call in progress, before what the call uses.
    act::timer::Timer m_lossTimer; ///< LOSS_TIMEOUT, on the system clock
};

} // namespace quadrille::rc
