#pragma once

#include <cstdint>

namespace quadrille::esc
{

/** @brief How an answer of the ESC to a request of telemetry was judged */
enum class EscAnswer : std::uint8_t
{
    VALID,          ///< It gives a report
    NONE,           ///< No byte came
    WRONG_SIZE,     ///< More or fewer bytes than an answer
    WRONG_CHECKSUM, ///< The last byte is not the checksum of the others
    ALL_ZERO        ///< Every byte is 0: its checksum holds, its values do not
};

} // namespace quadrille::esc
