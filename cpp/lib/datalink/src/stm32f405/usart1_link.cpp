#include "datalink/stm32f405/usart1_link.hpp"

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/stm32f405/usart_port.hpp"
#include "uart/utilities/ring_read.hpp"
#include "worker/services/abs_worker.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <portmacro.h>
#include <projdefs.h>
#include <semphr.h>
#include <task.h>

#include <cstddef>
#include <cstdint>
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

Usart1Link::Usart1Link(uart::AbsUartPort &port, worker::AbsWorker &worker)
    : m_port(port),
      m_worker(worker),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

Usart1Link::StartResult Usart1Link::start(AbsLinkListener &listener)
{
    if (!m_workerStarted)
    {
        if (m_worker.start(*this) != worker::AbsWorker::StartResult::OK)
        {
            return StartResult::NO_CONTEXT;
        }
        m_workerStarted = true;
    }

    // The worker reads from the start of the ring, which the port fills from its start, with a
    // decoder that holds nothing of a run before: it waits for the mutex until both are set. One
    // link of the port at once: a port started already is left as it is.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    const bool started = m_port.start(*this) == uart::AbsUartPort::StartResult::OK;
    if (started)
    {
        m_listener = &listener;
        m_decoder = FramingDecoder{m_decoderBuffer};
        taskENTER_CRITICAL();
        m_counts = {};
        taskEXIT_CRITICAL();
    }
    xSemaphoreGive(m_callMutex);
    return started ? StartResult::OK : StartResult::NO_CONTEXT;
}

void Usart1Link::stop()
{
    m_port.stop();

    // Waits for a read of the ring in progress: the worker holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
}

AbsLink::SendResult Usart1Link::send(Neighbour /*to*/, std::span<const std::uint8_t> block)
{
    const std::size_t size = framing::encodeStreamFrame(block, m_frame);
    if (size == 0)
    {
        return SendResult::FAILED;
    }
    const std::span<const std::uint8_t> frame = std::span<const std::uint8_t>(m_frame).first(size);
    return m_port.send(frame) == uart::AbsUartPort::SendResult::OK ? SendResult::OK
                                                                   : SendResult::FAILED;
}

AbsLink::SendResult Usart1Link::broadcast(std::span<const std::uint8_t> block)
{
    return send(NEIGHBOUR, block);
}

std::size_t Usart1Link::flush()
{
    return 0;
}

TransportCounters Usart1Link::counters() const
{
    taskENTER_CRITICAL();
    TransportCounters counts = m_counts;
    taskEXIT_CRITICAL();
    const uart::UartCounters line = m_port.counters();
    counts.lostBytes = line.overruns;
    counts.lineErrors = line.lineErrors;
    return counts;
}

void Usart1Link::onReceivedFromInterrupt()
{
    m_worker.wakeUpFromInterrupt();
}

void Usart1Link::onWakeUp()
{
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    if (m_listener != nullptr)
    {
        readReceived(*m_listener);
    }
    xSemaphoreGive(m_callMutex);
}

void Usart1Link::readReceived(AbsLinkListener &listener)
{
    const uart::ring::Pieces pieces = m_port.takeReceived();
    const auto give = [&listener](std::span<const std::uint8_t> block) {
        listener.onFrame(NEIGHBOUR, block);
    };
    m_decoder.feed(pieces.first, give);
    m_decoder.feed(pieces.second, give);

    const TransportCounters decoded = m_decoder.counters();
    taskENTER_CRITICAL();
    m_counts.droppedCobs = decoded.droppedCobs;
    m_counts.droppedCrc = decoded.droppedCrc;
    m_counts.droppedOversize = decoded.droppedOversize;
    taskEXIT_CRITICAL();
}

} // namespace quadrille::datalink
