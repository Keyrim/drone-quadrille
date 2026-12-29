#include "hmi/services/hmi_manager.hpp"

#include "flight/models/flight_data.hpp"
#include "hmi/utilities/led_sequence_of.hpp"
#include "led/services/led_manager.hpp"

namespace quadrille::hmi
{

HmiManager::HmiManager(led::LedManager &led)
    : m_led(led)
{
}

bool HmiManager::init()
{
    return true;
}

void HmiManager::onFlightData(const flight::FlightData &data)
{
    m_led.play(ledSequenceOf(data));
}

} // namespace quadrille::hmi
