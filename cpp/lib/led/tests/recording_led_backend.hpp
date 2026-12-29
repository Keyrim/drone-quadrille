#pragma once

#include "led/services/abs_led_backend.hpp"

namespace quadrille::led
{

/** @brief A LED for the tests: keeps whether it is lit */
class RecordingLedBackend final : public AbsLedBackend
{
  public:
    void start() override
    {
        isStarted = true;
        isOn = false;
    }

    void set(bool isOn) override
    {
        this->isOn = isOn;
    }

    bool isStarted{false}; ///< Whether start() was called
    bool isOn{true};       ///< Whether the LED is lit; until start(), as nobody holds it
};

} // namespace quadrille::led
