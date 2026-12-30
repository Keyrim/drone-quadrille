#pragma once

#include "flight/services/abs_flight_listener.hpp"

namespace quadrille::flight
{

struct FlightData;

/** @brief A listener of the flight that does nothing */
class NullFlightListener final : public AbsFlightListener
{
  public:
    /** @brief Ignore the data */
    void onFlightData(const FlightData & /*data*/) override
    {
    }
};

} // namespace quadrille::flight
