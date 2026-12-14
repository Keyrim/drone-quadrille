#pragma once

#include <optional>

namespace quadrille::baro
{

/**
 * @brief What a barometer measures
 * @note A measure is empty when it was not measured.
 */
struct BaroMeasures
{
    std::optional<float> pressure;    ///< The pressure, in Pa
    std::optional<float> temperature; ///< The temperature, in degrees Celsius
};

} // namespace quadrille::baro
