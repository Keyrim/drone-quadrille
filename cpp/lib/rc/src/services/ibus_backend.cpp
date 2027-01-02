#include "rc/services/ibus_backend.hpp"

#include "rc/constants/rc_constants.hpp"
#include "rc/models/rc_backend_counters.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/services/ibus_decoder.hpp"
#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/utilities/ring_read.hpp"

#include <cstdint>
#include <span>

namespace quadrille::rc
{

static_assert(IbusBackend::RECEIVE_RING_SIZE / IbusDecoder::FRAME_SIZE <= MOST_FRAMES_A_TURN,
              "a full receive ring holds no more frames than rc says it tells in one turn");

IbusBackend::IbusBackend(uart::AbsUartPort &port)
    : m_port(port)
{
}

AbsRcBackend::StartResult IbusBackend::start(AbsRcBackendListener &listener)
{
    m_listener = &listener;
    if (m_port.start(*this) != uart::AbsUartPort::StartResult::OK)
    {
        m_listener = nullptr;
        return StartResult::NO_LINE;
    }
    return StartResult::OK;
}

void IbusBackend::take()
{
    const uart::ring::Pieces pieces = m_port.takeReceived();
    feed(pieces.first);
    feed(pieces.second);
}

RcBackendCounters IbusBackend::counters() const
{
    const uart::UartCounters line = m_port.counters();
    return RcBackendCounters{.validFrames = m_validFrames,
                             .droppedFrames = m_droppedFrames,
                             .skippedBytes = m_decoder.skippedBytes(),
                             .overruns = line.overruns,
                             .lineErrors = line.lineErrors,
                             .laps = line.laps};
}

void IbusBackend::onReceivedFromInterrupt()
{
    if (m_listener != nullptr)
    {
        m_listener->onReceivedFromInterrupt();
    }
}

void IbusBackend::feed(std::span<const std::uint8_t> bytes)
{
    m_decoder.feed(
        bytes,
        [this](const RcChannels &channels) {
            ++m_validFrames;
            m_listener->onFrame(channels);
        },
        [this]() {
            ++m_droppedFrames;
            m_listener->onFrameDropped();
        });
}

} // namespace quadrille::rc
