#pragma once

namespace quadrille::sim
{

/**
 * @brief Get the pressure of the standard atmosphere, as the barometer of Gazebo calculates it
 * @param altitude The altitude above the sea, in m, below 44 km
 * @return The pressure, in pascal
 */
[[nodiscard]] double pressureAt(double altitude);

} // namespace quadrille::sim
