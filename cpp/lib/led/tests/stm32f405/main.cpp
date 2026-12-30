// led-board-check: the two LEDs of the flight controller board, one after the other, each with the
// five sequences of led, again and again. `scripts/logs.sh stm32f405` names the pin and the
// sequence as each starts. It grades nothing: the person at the bench looks at which pin lights
// its LED, and whether the sequences are told apart by eye. It drives nothing else, and reads no
// key.

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "led/services/abs_led_backend.hpp"
#include "led/services/led_manager.hpp"
#include "led/stm32f405/gpio_led_backend.hpp"
#include "led/stm32f405/led_pin.hpp"
#include "led/types/led_event.hpp"
#include "led/types/led_sequence.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace
{

using quadrille::led::LedPin;
using quadrille::led::LedSequence;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of led: below the timers, above the task */
constexpr UBaseType_t LED_PRIORITY = configMAX_PRIORITIES - 2U;

/** @brief The size of the stack of the object of led, in bytes */
constexpr std::size_t LED_STACK_BYTES = 1024;

/** @brief The priority of the task, which only asks for the sequences */
constexpr UBaseType_t CHECK_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The depth of the stack of the task, in words: 4 KB */
constexpr std::size_t CHECK_STACK_DEPTH = 1024;

/** @brief How long each sequence plays, in milliseconds */
constexpr std::uint32_t SEQUENCE_MS = 5000;

/** @brief A pin, and its name in the logs */
struct NamedPin
{
    LedPin pin;            ///< The pin
    std::string_view name; ///< Its name
};

/** @brief A sequence, and its name in the logs */
struct NamedSequence
{
    LedSequence sequence;  ///< The sequence
    std::string_view name; ///< Its name
};

/** @brief The pins, in the order they are tried */
constexpr std::array<NamedPin, 2> PINS{{
    {.pin = LedPin::PC13, .name = "PC13"},
    {.pin = LedPin::PC14, .name = "PC14"},
}};

/** @brief The sequences, in the order they play on each pin */
constexpr std::array<NamedSequence, 5> SEQUENCES{{
    {.sequence = LedSequence::ONE_FLASH, .name = "one flash"},
    {.sequence = LedSequence::TWO_FLASHES, .name = "two flashes"},
    {.sequence = LedSequence::THREE_FLASHES, .name = "three flashes"},
    {.sequence = LedSequence::FOUR_FLASHES, .name = "four flashes"},
    {.sequence = LedSequence::FAST_FLASHES, .name = "fast flashes"},
}};

/** @brief The two LEDs as one: what led asks goes to the pin under test, the other is off */
class LedUnderTest final : public quadrille::led::AbsLedBackend
{
  public:
    void start() override
    {
        m_pc13.start();
        m_pc14.start();
    }

    void set(bool isOn) override
    {
        const LedPin tested = m_tested.load();
        m_pc13.set(isOn && tested == LedPin::PC13);
        m_pc14.set(isOn && tested == LedPin::PC14);
    }

    /**
     * @brief Choose the pin under test, from the next step of the sequence
     * @param pin The pin
     */
    void test(LedPin pin)
    {
        m_tested.store(pin);
    }

  private:
    quadrille::led::GpioLedBackend m_pc13{LedPin::PC13};
    quadrille::led::GpioLedBackend m_pc14{LedPin::PC14};
    std::atomic<LedPin> m_tested{LedPin::PC13}; ///< Chosen by the task, read by the object of led
};

// The program lives as long as the board runs: its objects are static, made before the scheduler
// starts.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the board, given for both clocks */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
LedUnderTest led;
act::ao::ActiveObject<quadrille::led::LedEvent, quadrille::led::LedManager::QUEUE_CAPACITY>
    ledEvents;
act::os::ThreadStack<LED_STACK_BYTES> ledStack;
quadrille::led::LedManager ledManager{clocks, ledEvents, led};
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

/** @brief The task: asks for each sequence on each pin, again and again; never returns */
[[noreturn]] void checkTask(void * /*unused*/)
{
    const quadrille::diag::Logger logger = diagManager.rootLogger().createSubLogger("led-check");
    for (;;)
    {
        for (const NamedPin &pin : PINS)
        {
            led.test(pin.pin);
            for (const NamedSequence &sequence : SEQUENCES)
            {
                logger.info() << pin.name << ": " << sequence.name;
                ledManager.play(sequence.sequence);
                vTaskDelay(pdMS_TO_TICKS(SEQUENCE_MS));
            }
        }
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21), then the object of led, the timers, the task, and the scheduler last. The counter
    // of the time first: the logs read it.
    timeCounter.start();
    if (!diagManager.init())
    {
        halt();
    }
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    if (!ledManager.init())
    {
        logger.error() << "led-board-check: led did not start";
        halt();
    }
    ledEvents.start(ledManager, {.name = "led", .priority = LED_PRIORITY, .stack = ledStack});
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    xTaskCreateStatic(&checkTask,
                      "check",
                      CHECK_STACK_DEPTH,
                      nullptr,
                      CHECK_PRIORITY,
                      checkStack.data(),
                      &checkTaskBuffer);
    logger.info() << "led-board-check started";
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    halt();
}
