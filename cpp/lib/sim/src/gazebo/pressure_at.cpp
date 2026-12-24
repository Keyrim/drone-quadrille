#include "gazebo/pressure_at.hpp"

#include <cmath>

namespace quadrille::sim
{

namespace
{

    constexpr double SEA_LEVEL_PRESSURE = 101325.0;  ///< In pascal
    constexpr double SEA_LEVEL_TEMPERATURE = 288.15; ///< In kelvin
    constexpr double TEMPERATURE_LAPSE = 0.0065;     ///< The cooling with the altitude, in K/m
    constexpr double EARTH_RADIUS = 6356766.0;       ///< In m
    constexpr double GRAVITY = 9.80665;              ///< In m/s²
    constexpr double AIR_MOLAR_MASS = 28.9644;       ///< In g/mol
    constexpr double GAS_CONSTANT = 8314.32;         ///< In g·m²/(s²·K·mol)

    /** @brief How the pressure follows the temperature: P / P0 = (T / T0) ^ EXPONENT */
    constexpr double EXPONENT = GRAVITY * AIR_MOLAR_MASS / (GAS_CONSTANT * TEMPERATURE_LAPSE);

} // namespace

double pressureAt(double altitude)
{
    // The geopotential altitude: the gravity of the sea level is so that of every altitude.
    const double geopotential = EARTH_RADIUS * altitude / (EARTH_RADIUS + altitude);
    const double temperature = SEA_LEVEL_TEMPERATURE - (TEMPERATURE_LAPSE * geopotential);
    return SEA_LEVEL_PRESSURE * std::pow(temperature / SEA_LEVEL_TEMPERATURE, EXPONENT);
}

} // namespace quadrille::sim
