#pragma once

#include "led/types/led_sequence.hpp"

namespace quadrille::flight
{
struct FlightData;
} // namespace quadrille::flight

namespace quadrille::hmi
{

/**
 * @brief The sequence of the LED for a state of the flight
 * @param data The state, and what is missing to arm
 * @return One flash when ready, fast flashes when armed; else two without the radio, three without
 *         the attitude, and four when the pilot has something to put right: the arm switch, the
 *         throttle or the tilt
 */
[[nodiscard]] led::LedSequence ledSequenceOf(const flight::FlightData &data);

} // namespace quadrille::hmi
