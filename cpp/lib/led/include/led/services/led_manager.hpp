#pragma once

#include "led/types/led_event.hpp"
#include "led/types/led_sequence.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::led
{

class AbsLedBackend;

/**
 * @brief The LED: plays one sequence of flashes, again and again, until it is given another
 * @note The handler of an active object it is given: play() and the call of its timer only post an
 *       event to it; its thread plays the steps, and is the only one that calls the backend once
 *       init() returned.
 * @note It logs nothing: nothing in it can fail.
 */
class LedManager : public act::foundation::AbsManager,
                   public act::ao::AbsActiveObjectHandler<LedEvent>
{
  public:
    /** @brief The events the object of led holds: every one that can wait, the one handled
     *         included, even when its thread is late by whole steps. 2 changes, the one handled and
     *         the next; 3 steps due, those of the last three starts of the timer; 1 step due more,
     *         of an older start, where the thread of the timers can be paused between taking a call
     *         and posting it, as on the laptop. A program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 + 3 + 1;

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the system clock times the steps; it must outlive the
     *        manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param backend The LED; must outlive the manager
     */
    LedManager(time::Clocks clocks,
               act::ao::AbsActiveObject<LedEvent> &events,
               AbsLedBackend &backend);

    /** @brief Nothing special */
    ~LedManager() override = default;

    LedManager(const LedManager &) = delete;
    LedManager(LedManager &&) = delete;
    LedManager &operator=(const LedManager &) = delete;
    LedManager &operator=(LedManager &&) = delete;

  public:
    /**
     * @brief Start the backend: the LED is off until the first sequence
     * @note Called once, before the object starts.
     * @return true; nothing in it can fail
     */
    bool init() override;

    /**
     * @brief Play a sequence from now on, from its beginning; the one that plays already goes on
     * @note From any thread, once init() returned; never waits. Of several calls made before the
     *       thread of the object runs, the last one counts.
     * @param sequence The sequence
     */
    void play(LedSequence sequence);

    /**
     * @brief Handle an event, in the thread of the object, in the order they came
     * @note A call of the timer started again since is dropped.
     * @param event The event
     */
    void handle(const LedEvent &event) override;

    /**
     * @brief Nothing: the LED is off until the first sequence
     * @note Defined here, through the one of the base, so that each file that includes this
     *       header instantiates the base's: a virtual function of a template left uninstantiated
     *       differs between compilers (portability-template-virtual-member-function), as in
     *       datalink.
     */
    void onStart() override
    {
        act::ao::AbsActiveObjectHandler<LedEvent>::onStart();
    }

  private:
    /**
     * @brief Post an event that must not be lost: a refusal is an assertion, as the capacity holds
     *        every event that can wait
     * @param event The event
     */
    void post(const LedEvent &event);

    /**
     * @brief Start the sequence asked last, unless it plays already
     * @param change The change
     */
    void take(const LedChange &change);

    /**
     * @brief Go on to the next step, the first one after the last
     * @param stepDue The call of the timer, with the number of its start
     */
    void take(const LedStepDue &stepDue);

    /** @brief Light the LED or put it out for the step that starts, and time its end */
    void startStep();

  private:
    act::ao::AbsActiveObject<LedEvent> &m_events;
    AbsLedBackend &m_backend;

    /** @brief The sequence asked last, by any thread; read once a change was posted */
    std::atomic<LedSequence> m_asked{LedSequence::ONE_FLASH};
    /** @brief Whether a change waits in the queue: set by play(), cleared when it is handled */
    std::atomic<bool> m_changeWaits{false};

    std::optional<LedSequence> m_playing; ///< The sequence that plays; empty before the first one
    std::uint32_t m_step{0};              ///< The step that runs: the even ones are the flashes

    // The timer last: destroyed first, waiting for its call in progress, before what the call uses.
    act::timer::Timer m_stepTimer; ///< The end of the step that runs, on the system clock
};

} // namespace quadrille::led
