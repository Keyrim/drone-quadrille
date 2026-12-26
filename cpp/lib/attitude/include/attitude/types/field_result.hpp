#pragma once

#include <cstdint>

namespace quadrille::attitude
{

/** @brief What became of a field given to a filter */
enum class FieldResult : std::uint8_t
{
    OK,                ///< It corrected the heading
    NORM_OUT_OF_RANGE, ///< Refused: it is not the field of the Earth
    TOO_VERTICAL,      ///< Refused: too little of it is horizontal to give the north
    NONE               ///< None was given
};

} // namespace quadrille::attitude
