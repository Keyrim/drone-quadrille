#pragma once

namespace quadrille::led
{

/** @brief A LED: what lights it */
class AbsLedBackend
{
  public:
    /**
     * @brief Take hold of the LED: it is off once this returns
     * @note Called once.
     */
    virtual void start() = 0;

    /**
     * @brief Light the LED, or put it out; never waits
     * @note Called once start() returned.
     * @param isOn Whether the LED is lit
     */
    virtual void set(bool isOn) = 0;

  protected:
    /** @brief No backend is destroyed through this interface */
    ~AbsLedBackend() = default;
};

} // namespace quadrille::led
