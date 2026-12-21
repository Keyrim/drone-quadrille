#pragma once

#include <cstdint>

namespace quadrille::rc
{

/**
 * @brief What the backend of the radio counts since the power-up
 * @note overruns, lineErrors and laps are those of the port. A lap of the receive ring by less
 *       than half of it is not counted: it shows as frames dropped or missing.
 */
struct RcBackendCounters
{
    std::uint32_t validFrames{};   ///< The frames with a right checksum
    std::uint32_t droppedFrames{}; ///< The frames with a wrong checksum
    std::uint32_t skippedBytes{};  ///< The bytes before a header, not of a frame
    std::uint32_t overruns{};      ///< The overruns of the USART, each a loss of one byte or more
    std::uint32_t lineErrors{};    ///< The bytes received with a framing or a noise error
    std::uint32_t laps{};          ///< The reads that found the receive ring lapped by the DMA
};

} // namespace quadrille::rc
