#pragma once

#include <cstdint>

namespace quadrille::rc
{

/**
 * @brief What the backend of the radio counts since the power-up
 * @note overruns and lineErrors are those of the port. Bytes that the DMA wrote over in the receive
 *       ring before the thread of rc took them are not counted: they show as frames dropped or
 * missing.
 */
struct RcBackendCounters
{
    std::uint32_t validFrames{};   ///< The frames with a right checksum
    std::uint32_t droppedFrames{}; ///< The frames with a wrong checksum
    std::uint32_t skippedBytes{};  ///< The bytes before a header, not of a frame
    std::uint32_t overruns{};      ///< The overruns of the USART, each a loss of one byte or more
    std::uint32_t lineErrors{};    ///< The bytes received with a framing or a noise error
};

} // namespace quadrille::rc
