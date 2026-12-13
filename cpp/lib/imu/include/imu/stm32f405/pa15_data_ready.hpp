#pragma once

#include "imu/services/abs_data_ready_pin.hpp"

namespace quadrille::imu
{

class AbsDataReadyListener;

/**
 * @brief The data ready of the GY-86 on the flight controller board: its INTA on PA15, read on
 *        the rising edge by the line 15 of EXTI
 * @note PA15 is an input with a pull-down, so that INTA unplugged reads low and gives no edge.
 *       It is JTDI at reset: the board is debugged over SWD only. The interrupt EXTI15_10 has
 *       the priority of the most urgent that may call FreeRTOS, and belongs to this class: one
 *       object, made at start-up, never destroyed.
 */
class Pa15DataReady final : public AbsDataReadyPin
{
  public:
    /** @brief Constructor; nothing is touched until start() */
    Pa15DataReady() = default;

    /** @brief Never destroyed: lives as long as the program */
    ~Pa15DataReady() override = default;

    Pa15DataReady(const Pa15DataReady &) = delete;
    Pa15DataReady(Pa15DataReady &&) = delete;
    Pa15DataReady &operator=(const Pa15DataReady &) = delete;
    Pa15DataReady &operator=(Pa15DataReady &&) = delete;

  public:
    /**
     * @copydoc AbsDataReadyPin::start
     * @note Once, from a task or before the scheduler, once the clocks of the chip are set.
     */
    [[nodiscard]] StartResult start(AbsDataReadyListener &listener) override;

    /** @brief Clear the pending bit of the line 15 and tell the listener; from the interrupt */
    void onInterrupt();

  private:
    AbsDataReadyListener *m_listener{nullptr}; ///< Told at each edge, from the interrupt
};

} // namespace quadrille::imu
