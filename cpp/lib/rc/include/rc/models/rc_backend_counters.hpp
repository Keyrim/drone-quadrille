#pragma once

#include <cstdint>

namespace quadrille::rc
{

/** @brief What the backend of the radio counts since the power-up */
struct RcBackendCounters
{
    std::uint32_t validFrames{};   ///< The frames with a right checksum
    std::uint32_t droppedFrames{}; ///< The frames with a wrong checksum
    std::uint32_t skippedBytes{};  ///< The bytes before a header, not of a frame
    std::uint32_t overruns{};      ///< The bytes lost by the UART or its ring
    std::uint32_t lineErrors{};    ///< The framing, noise or parity errors of the line
};

} // namespace quadrille::rc
