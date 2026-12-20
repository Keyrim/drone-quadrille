#pragma once

#include "time/types/clocks.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::time
{

class AbsCompareListener;

/**
 * @brief The counter of the time on the STM32F405: TIM5, a 32-bit timer, at 1 MHz, extended to
 *        64 bits by counting its overflows, with a compare channel for each of its users
 * @note TIM5 and its interrupt belong to this class: one object, made at start-up, never
 *       destroyed. Its interrupt has the priority of the most urgent that may call FreeRTOS.
 */
class Tim5Counter
{
  public:
    /** @brief A compare channel of TIM5 */
    enum class Channel : std::uint8_t
    {
        CH1, ///< Channel 1
        CH2, ///< Channel 2
        CH3, ///< Channel 3
    };

    /** @brief The number of channels used */
    static constexpr std::size_t CHANNEL_COUNT = 3;

  public:
    /** @brief Constructor; the counter does not run yet */
    Tim5Counter();

    ~Tim5Counter() = default;

    Tim5Counter(const Tim5Counter &) = delete;
    Tim5Counter(Tim5Counter &&) = delete;
    Tim5Counter &operator=(const Tim5Counter &) = delete;
    Tim5Counter &operator=(Tim5Counter &&) = delete;

  public:
    /**
     * @brief Start the counter from zero, at 1 MHz from the clock of the timers; nothing if it
     *        already runs
     * @note At start-up, once the clocks of the chip are set: reads SystemCoreClock and the
     *       prescaler of APB1.
     */
    void start();

    /**
     * @brief Get the time since the start of the counter
     * @note Callable from an interrupt.
     * @return The time, to the microsecond
     */
    [[nodiscard]] Duration now() const;

    /**
     * @brief Give the listener of a channel
     * @param channel The channel
     * @param listener Called in the interrupt when the channel matches; must outlive the counter
     */
    void attach(Channel channel, AbsCompareListener &listener);

    /**
     * @brief Make a channel match when the low 32 bits of the counter reach a value
     * @note The match of a channel is always enabled: it matches again at the same value one
     *       turn of the counter later, about 71 minutes.
     * @param channel The channel
     * @param value The low 32 bits of the time of the match, in microseconds
     */
    void armCompare(Channel channel, std::uint32_t value);

    /** @brief Handle the interrupt of TIM5: the overflows and the matches */
    void onInterrupt();

  private:
    std::atomic<std::uint32_t> m_overflows{0};
    std::array<AbsCompareListener *, CHANNEL_COUNT> m_listeners{};
    bool m_started{false};
};

} // namespace quadrille::time
