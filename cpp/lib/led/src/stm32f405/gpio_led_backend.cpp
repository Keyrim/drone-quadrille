#include "led/stm32f405/gpio_led_backend.hpp"

#include "led/stm32f405/led_pin.hpp"

#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_gpio.h>

namespace quadrille::led
{

namespace
{

    // The address of the peripheral, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief GPIOC, the port of the two pins */
    GPIO_TypeDef *gpioc()
    {
        return GPIOC;
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

} // namespace

GpioLedBackend::GpioLedBackend(LedPin pin)
    : m_pin(pin == LedPin::PC13 ? LL_GPIO_PIN_13 : LL_GPIO_PIN_14)
{
}

void GpioLedBackend::start()
{
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOC);
    // The level before the output: the LED does not flash as the pin starts to drive it.
    set(false);
    LL_GPIO_SetPinSpeed(gpioc(), m_pin, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetPinOutputType(gpioc(), m_pin, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinPull(gpioc(), m_pin, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(gpioc(), m_pin, LL_GPIO_MODE_OUTPUT);
}

void GpioLedBackend::set(bool isOn)
{
    // One write of BSRR: the other pins of the port are not touched.
    if (isOn)
    {
        LL_GPIO_SetOutputPin(gpioc(), m_pin);
    }
    else
    {
        LL_GPIO_ResetOutputPin(gpioc(), m_pin);
    }
}

} // namespace quadrille::led
