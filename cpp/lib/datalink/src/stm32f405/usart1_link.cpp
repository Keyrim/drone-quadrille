#include "datalink/stm32f405/usart1_link.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/stm32f405/usart_port.hpp"
#include "uart/utilities/ring_read.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>

namespace quadrille::datalink
{

namespace
{

    /** @brief The one neighbour of the line */
    constexpr Neighbour NEIGHBOUR = 0;

    static_assert(0 < Usart1Link::RECEIVE_RING_SIZE &&
                      Usart1Link::RECEIVE_RING_SIZE <= uart::UsartPort::MAX_RING_SIZE &&
                      Usart1Link::SEND_RING_SIZE <= uart::UsartPort::MAX_RING_SIZE,
                  "the receive ring of a port is not empty, and a ring is moved by one transfer of "
                  "the DMA");

} // namespace

Usart1Link::Usart1Link(uart::AbsUartPort &port)
    : m_port(port)
{
}

Usart1Link::StartResult Usart1Link::start(AbsLinkListener &listener)
{
    // The thread of the listener reads from the start of the ring, which the port fills from its
    // start, with a decoder that holds nothing of a run before: it waits for the mutex until both
    // are set. The listener is set before the port starts, whose interrupt tells it. One link of
    // the port at once: a port started already is left as it is.
    const std::lock_guard lock{m_callMutex};
    if (m_listener.load(std::memory_order_acquire) != nullptr)
    {
        return StartResult::NO_CONTEXT;
    }
    m_decoder = FramingDecoder{m_decoderBuffer};
    {
        const std::lock_guard counts{m_countsGuard};
        m_counts = {};
    }
    m_listener.store(&listener, std::memory_order_release);
    if (m_port.start(*this) != uart::AbsUartPort::StartResult::OK)
    {
        m_listener.store(nullptr, std::memory_order_release);
        return StartResult::NO_CONTEXT;
    }
    return StartResult::OK;
}

void Usart1Link::stop()
{
    // The interrupt of the port, which reads the listener, ends with the port.
    m_port.stop();

    // Waits for a read of the ring in progress: the thread of the listener holds the mutex during
    // it.
    const std::lock_guard lock{m_callMutex};
    m_listener.store(nullptr, std::memory_order_release);
}

void Usart1Link::receivePending()
{
    const std::lock_guard lock{m_callMutex};
    AbsLinkListener *const listener = m_listener.load(std::memory_order_acquire);
    if (listener == nullptr)
    {
        return;
    }
    const uart::ring::Pieces pieces = m_port.takeReceived();
    AbsBulkListener *const bulk = m_bulkListener.load(std::memory_order_acquire);
    const auto give = [listener, bulk](std::span<const std::uint8_t> decoded) {
        if (!codec::isOfBulkLane(decoded))
        {
            listener->onFrame(NEIGHBOUR, decoded);
        }
        else if (bulk != nullptr)
        {
            bulk->onBulkAck(NEIGHBOUR, decoded);
        }
    };
    m_decoder.feed(pieces.first, give);
    m_decoder.feed(pieces.second, give);

    const TransportCounters decoded = m_decoder.counters();
    const std::lock_guard counts{m_countsGuard};
    m_counts.droppedCobs = decoded.droppedCobs;
    m_counts.droppedCrc = decoded.droppedCrc;
    m_counts.droppedOversize = decoded.droppedOversize;
}

AbsLink::SendResult Usart1Link::send(Neighbour /*to*/, std::span<const std::uint8_t> frame)
{
    const std::size_t size = framing::encodeStreamFrame(frame, m_encodedFrame);
    if (size == 0)
    {
        return SendResult::FAILED;
    }
    const std::span<const std::uint8_t> encoded =
        std::span<const std::uint8_t>(m_encodedFrame).first(size);
    return m_port.send(encoded) == uart::AbsUartPort::SendResult::OK ? SendResult::OK
                                                                     : SendResult::FAILED;
}

AbsLink::SendResult Usart1Link::broadcast(std::span<const std::uint8_t> frame)
{
    return send(NEIGHBOUR, frame);
}

void Usart1Link::setBulkListener(AbsBulkListener *listener)
{
    m_bulkListener.store(listener, std::memory_order_release);
}

AbsLink::SendResult Usart1Link::sendBulk(Neighbour /*to*/, std::span<const std::uint8_t> block)
{
    const std::size_t size =
        framing::encodeStreamFrameBeforeRaw(block.first(BULK_HEADER_SIZE), m_encodedFrame);
    const std::span<const std::uint8_t> header =
        std::span<const std::uint8_t>(m_encodedFrame).first(size);
    return m_port.sendInPlace(header, block.subspan(BULK_HEADER_SIZE)) ==
                   uart::AbsUartPort::SendResult::OK
               ? SendResult::OK
               : SendResult::FAILED;
}

AbsLink::SendResult Usart1Link::sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack)
{
    return send(to, ack);
}

std::size_t Usart1Link::flush()
{
    return 0;
}

TransportCounters Usart1Link::counters() const
{
    TransportCounters counts;
    {
        const std::lock_guard guard{m_countsGuard};
        counts = m_counts;
    }
    const uart::UartCounters line = m_port.counters();
    // Both lose bytes of the line: lostBytes counts each time bytes were lost, whatever the cause.
    counts.lostBytes = line.overruns + line.laps;
    counts.lineErrors = line.lineErrors;
    return counts;
}

void Usart1Link::onReceivedFromInterrupt()
{
    AbsLinkListener *const listener = m_listener.load(std::memory_order_acquire);
    if (listener != nullptr)
    {
        listener->onReceiveDue();
    }
}

} // namespace quadrille::datalink
