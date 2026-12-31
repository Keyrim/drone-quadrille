#pragma once

#include "flight/models/flight_data.hpp"

namespace quadrille::flight
{

/** @brief What a component that takes the state of the flight implements */
class AbsFlightListener
{
  public:
    /**
     * @brief The state of the flight, or what is missing to arm, has changed
     * @note Called once from init() of flight, then from the thread of the object of flight, at
     *       each change only, once the motors are cut or released. What cuts them waits meanwhile:
     *       it must be short and never wait.
     * @param data The data; valid only during the call
     */
    virtual void onFlightData(const FlightData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsFlightListener() = default;
};

} // namespace quadrille::flight
