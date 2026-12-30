#pragma once

#include "flight/services/abs_flight_listener.hpp"

#include <act_foundation/services/abs_manager.hpp>

namespace quadrille::flight
{
struct FlightData;
} // namespace quadrille::flight

namespace quadrille::led
{
class LedManager;
} // namespace quadrille::led

namespace quadrille::hmi
{

/**
 * @brief What the drone shows by itself: the state of the flight, on its LED
 * @note It has no thread: it only passes to led the sequence of each state it is told, in the
 *       thread that tells it.
 * @note It logs nothing: nothing in it can fail.
 */
class HmiManager final : public act::foundation::AbsManager, public flight::AbsFlightListener
{
  public:
    /**
     * @brief Constructor
     * @param led What plays the sequences; must outlive the manager
     */
    explicit HmiManager(led::LedManager &led);

    /** @brief Nothing special */
    ~HmiManager() override = default;

    HmiManager(const HmiManager &) = delete;
    HmiManager(HmiManager &&) = delete;
    HmiManager &operator=(const HmiManager &) = delete;
    HmiManager &operator=(HmiManager &&) = delete;

  public:
    /**
     * @brief Nothing to start: the LED shows the first state it is told
     * @note Called once, after the init() of led.
     * @return true; nothing in it can fail
     */
    bool init() override;

    /**
     * @brief Play the sequence of the state; never waits
     * @param data The state, and what is missing to arm
     */
    void onFlightData(const flight::FlightData &data) override;

  private:
    led::LedManager &m_led;
};

} // namespace quadrille::hmi
