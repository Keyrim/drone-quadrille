#include "led/services/led_manager.hpp"

#include "led/constants/led_timings.hpp"
#include "led/services/abs_led_backend.hpp"
#include "led/types/led_event.hpp"
#include "led/types/led_sequence.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstdint>
#include <variant>

namespace quadrille::led
{

namespace
{

    /** @brief A group of flashes, and the pause after it. Each flash is two steps, on then off */
    struct Shape
    {
        std::uint32_t flashes;            ///< The flashes of the group
        act::os::Clock::duration flash;   ///< How long each one lasts
        act::os::Clock::duration between; ///< How long the LED is off between two of them
        act::os::Clock::duration pause;   ///< How long it is off after the last one
    };

    /** @brief The shape of a sequence */
    Shape shapeOf(LedSequence sequence)
    {
        std::uint32_t flashes{1};
        switch (sequence)
        {
            case LedSequence::ONE_FLASH:
                break;
            case LedSequence::TWO_FLASHES:
                flashes = 2;
                break;
            case LedSequence::THREE_FLASHES:
                flashes = 3;
                break;
            case LedSequence::FOUR_FLASHES:
                flashes = 4;
                break;
            case LedSequence::FAST_FLASHES:
                return {.flashes = 1,
                        .flash = FAST_FLASH,
                        .between = FAST_PAUSE,
                        .pause = FAST_PAUSE};
        }
        return {.flashes = flashes, .flash = FLASH, .between = BETWEEN_FLASHES, .pause = PAUSE};
    }

} // namespace

LedManager::LedManager(time::Clocks clocks,
                       act::ao::AbsActiveObject<LedEvent> &events,
                       AbsLedBackend &backend)
    : m_events(events),
      m_backend(backend),
      m_stepTimer(clocks.system,
                  [this](act::timer::Timer::StartId start) { post(LedStepDue{start}); })
{
}

bool LedManager::init()
{
    m_backend.start();
    return true;
}

void LedManager::play(LedSequence sequence)
{
    m_asked.store(sequence, std::memory_order_release);
    // One change at most waits, and its handling reads the sequence asked last.
    if (!m_changeWaits.exchange(true, std::memory_order_acq_rel))
    {
        post(LedChange{});
    }
}

void LedManager::handle(const LedEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void LedManager::post(const LedEvent &event)
{
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(event);
    ACT_OS_ASSERT(isAccepted && "the queue of led holds every event that can wait");
}

void LedManager::take(const LedChange & /*change*/)
{
    // Cleared first: a sequence asked from now on posts a change of its own.
    m_changeWaits.exchange(false, std::memory_order_acq_rel);
    const LedSequence asked = m_asked.load(std::memory_order_acquire);
    if (m_playing == asked)
    {
        return;
    }
    m_playing = asked;
    m_step = 0;
    startStep();
}

void LedManager::take(const LedStepDue &stepDue)
{
    // A call that a pass had taken when another sequence started.
    if (!m_stepTimer.isCurrent(stepDue.start))
    {
        return;
    }
    ++m_step;
    startStep();
}

void LedManager::startStep()
{
    if (!m_playing.has_value())
    {
        return;
    }
    const Shape shape = shapeOf(*m_playing);
    m_step %= 2 * shape.flashes;
    const bool isFlash = m_step % 2 == 0;
    act::os::Clock::duration duration = shape.flash;
    if (!isFlash)
    {
        const bool isLast = m_step + 1 == 2 * shape.flashes;
        duration = isLast ? shape.pause : shape.between;
    }
    m_backend.set(isFlash);
    m_stepTimer.startOnce(duration);
}

} // namespace quadrille::led
