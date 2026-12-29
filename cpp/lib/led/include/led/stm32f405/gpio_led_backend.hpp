#pragma once

#include "led/services/abs_led_backend.hpp"
#include "led/stm32f405/led_pin.hpp"

#include <cstdint>

namespace quadrille::led
{

/**
 * @brief A LED of the flight controller board: a push-pull output, high to light it
 * @note ST limits PC13 and PC14 to 3 mA and 2 MHz, and says not to light a LED from them (RM0090,
 *       the battery backup domain): the LEDs of the board take more. So the slowest output, and
 *       short flashes rather than a steady light.
 */
class GpioLedBackend final : public AbsLedBackend
{
  public:
    /**
     * @brief Constructor; nothing is touched until start()
     * @param pin The pin of the LED; nothing else drives it
     */
    explicit GpioLedBackend(LedPin pin);

    /**
     * @copydoc AbsLedBackend::start
     * @note From a task or before the scheduler, once the clocks of the chip are set.
     */
    void start() override;

    /** @copydoc AbsLedBackend::set */
    void set(bool isOn) override;

  private:
    std::uint32_t m_pin; ///< The pin of GPIOC, as the driver of ST names it
};

} // namespace quadrille::led
