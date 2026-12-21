#include "datalink/esp32c3/esp_uart_link.hpp"

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

namespace
{

    /** @brief The priority of the receive task: below the tasks of the clocks, above the task of
     *         datalink, so that it is never late behind its work */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 4U;

    /** @brief The one neighbour of the line */
    constexpr Neighbour NEIGHBOUR = 0;

    /** @brief The UART of the link */
    constexpr uart_port_t PORT = UART_NUM_1;

    /** @brief The pins of the link: TX, then RX */
    constexpr int TX_PIN = 4;
    constexpr int RX_PIN = 3;

    /** @brief The bytes in the receive FIFO that raise an event: the FIFO has 128, and the
     *         interrupt of the driver empties it into the receive ring, so with a quarter of it
     *         the interrupt has 96 bytes, 0.48 ms at 2 Mbaud, to come before an overflow */
    constexpr int RX_FIFO_THRESHOLD = 32;

    /** @brief The silence that raises an event for the bytes below the threshold, in times of a
     *         symbol of the UART */
    constexpr std::uint8_t RX_TIMEOUT_SYMBOLS = 3;

    /** @brief How long the task waits for an event before it looks whether stop() asked it to end:
     *         the most stop() waits */
    constexpr TickType_t EVENT_WAIT = pdMS_TO_TICKS(20);

    /** @brief The room above twice the frame that send() asks of the driver. A write makes a
     *         descriptor item of 20 bytes in the NOSPLIT ring of the driver, then items of the
     *         frame, each of which has to find its place in one piece, else uart_write_bytes()
     *         waits for the interrupt to free the ring. uart_get_tx_buffer_free_size() is the
     *         sum of the two free pieces of the ring, each less its item header, aligned down,
     *         less the descriptor: at least 28 bytes under the real free space. With the real
     *         free space G at least 2a + 36, a the frame aligned up to 4, the descriptor leaves
     *         a piece of at least (G - 20) / 2 >= a + 8 whether it goes to the end of the ring or
     *         wraps, so the frame is one item and fits. The interrupt only frees space, and
     *         send() is the one writer. 16 bytes more than 2a + 8 cover the rounding of the
     *         estimate of the driver. */
    constexpr std::size_t SEND_ROOM_SLACK = 16;

    /** @brief Get a size rounded up to a multiple of 4, as the ring of the driver aligns items */
    constexpr std::size_t alignedUp(std::size_t size)
    {
        return (size + 3U) & ~static_cast<std::size_t>(3U);
    }

    /** @brief The link that owns UART_NUM_1, while started */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): one link at a time
    std::atomic<const EspUartLink *> owner{nullptr};

} // namespace

EspUartLink::EspUartLink(std::uint32_t baud)
    : m_baud(baud),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer)),
      m_end(xSemaphoreCreateBinaryStatic(&m_endBuffer)),
      m_sendMutex(xSemaphoreCreateMutexStatic(&m_sendMutexBuffer)),
      m_countsMutex(xSemaphoreCreateMutexStatic(&m_countsMutexBuffer))
{
}

EspUartLink::StartResult EspUartLink::start(AbsLinkListener &listener)
{
    // One link of UART_NUM_1 at once: the driver belongs to one object.
    const EspUartLink *free = nullptr;
    if (!owner.compare_exchange_strong(free, this))
    {
        return StartResult::NO_CONTEXT;
    }
    if (m_task.load() == nullptr)
    {
        const TaskHandle_t task = xTaskCreateStatic(&EspUartLink::TaskEntry,
                                                    "uart1",
                                                    STACK_DEPTH,
                                                    this,
                                                    TASK_PRIORITY,
                                                    m_stack.data(),
                                                    &m_taskBuffer);
        if (task == nullptr)
        {
            owner.store(nullptr);
            return StartResult::NO_CONTEXT;
        }
        m_task.store(task);
    }

    const uart_config_t config{
        .baud_rate = static_cast<int>(m_baud),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .rx_glitch_filt_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {},
    };
    if (uart_param_config(PORT, &config) != ESP_OK ||
        uart_set_pin(PORT, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
        uart_driver_install(PORT,
                            static_cast<int>(RECEIVE_RING_SIZE),
                            static_cast<int>(SEND_RING_SIZE),
                            static_cast<int>(EVENT_QUEUE_SIZE),
                            &m_events,
                            0) != ESP_OK)
    {
        owner.store(nullptr);
        return StartResult::NO_CONTEXT;
    }
    // The threshold and the timeout are those of the driver, set once it is installed.
    if (uart_set_rx_full_threshold(PORT, RX_FIFO_THRESHOLD) != ESP_OK ||
        uart_set_rx_timeout(PORT, RX_TIMEOUT_SYMBOLS) != ESP_OK)
    {
        uart_driver_delete(PORT);
        m_events = nullptr;
        owner.store(nullptr);
        return StartResult::NO_CONTEXT;
    }

    // The task is parked: nothing else touches these until it is woken below.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    m_decoder = FramingDecoder{m_decoderBuffer};
    xSemaphoreGive(m_callMutex);
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    m_counts = {};
    xSemaphoreGive(m_countsMutex);
    xSemaphoreTake(m_sendMutex, portMAX_DELAY);
    m_started = true;
    xSemaphoreGive(m_sendMutex);

    m_serving.store(true);
    xTaskNotifyGive(m_task.load());
    return StartResult::OK;
}

void EspUartLink::stop()
{
    // From here, send() refuses: it never writes to the driver again. A write in progress ends
    // first, as it holds the mutex.
    xSemaphoreTake(m_sendMutex, portMAX_DELAY);
    const bool started = m_started;
    m_started = false;
    xSemaphoreGive(m_sendMutex);
    if (!started)
    {
        return;
    }
    // The task ends its handling of the event in progress, then leaves: no call of the listener
    // runs after it gives m_end, and it reads the driver no more.
    m_serving.store(false);
    xSemaphoreTake(m_end, portMAX_DELAY);
    uart_driver_delete(PORT);
    m_events = nullptr;
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
    owner.store(nullptr);
}

void EspUartLink::receivePending()
{
}

AbsLink::SendResult EspUartLink::send(Neighbour /*to*/, std::span<const std::uint8_t> block)
{
    xSemaphoreTake(m_sendMutex, portMAX_DELAY);
    SendResult result = SendResult::FAILED;
    if (m_started)
    {
        const std::size_t size = framing::encodeStreamFrame(block, m_frame);
        std::size_t free = 0;
        // With this room, the write copies the frame into the ring and does not wait: see
        // SEND_ROOM_SLACK.
        if (size != 0 && uart_get_tx_buffer_free_size(PORT, &free) == ESP_OK &&
            free >= 2U * alignedUp(size) + SEND_ROOM_SLACK &&
            uart_write_bytes(PORT, m_frame.data(), size) == static_cast<int>(size))
        {
            result = SendResult::OK;
        }
    }
    xSemaphoreGive(m_sendMutex);
    return result;
}

AbsLink::SendResult EspUartLink::broadcast(std::span<const std::uint8_t> block)
{
    return send(NEIGHBOUR, block);
}

std::size_t EspUartLink::flush()
{
    return 0;
}

TransportCounters EspUartLink::counters() const
{
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    const TransportCounters counts = m_counts;
    xSemaphoreGive(m_countsMutex);
    return counts;
}

std::uint32_t EspUartLink::minimumFreeStackBytes() const
{
    const TaskHandle_t task = m_task.load();
    if (task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(task));
}

void EspUartLink::TaskEntry(void *link)
{
    static_cast<EspUartLink *>(link)->run();
}

void EspUartLink::run()
{
    for (;;)
    {
        // Parked between a stop() and the next start().
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        serve();
        xSemaphoreGive(m_end);
    }
}

void EspUartLink::serve()
{
    uart_event_t event{};
    while (m_serving.load())
    {
        if (xQueueReceive(m_events, &event, EVENT_WAIT) != pdTRUE)
        {
            continue;
        }
        xSemaphoreTake(m_callMutex, portMAX_DELAY);
        handle(event);
        xSemaphoreGive(m_callMutex);
    }
}

void EspUartLink::handle(const uart_event_t &event)
{
    switch (event.type)
    {
        case UART_DATA:
            readReceived();
            break;
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            // The bytes that came are lost, and the frame they cut with them: the decoder drops it
            // at its CRC, and starts again at the next delimiter.
            addLostBytes();
            uart_flush_input(PORT);
            xQueueReset(m_events);
            break;
        case UART_FRAME_ERR:
        case UART_PARITY_ERR:
            addLineError();
            break;
        default:
            break;
    }
}

void EspUartLink::readReceived()
{
    if (m_listener == nullptr)
    {
        return;
    }
    AbsLinkListener &listener = *m_listener;
    const auto give = [&listener](std::span<const std::uint8_t> block) {
        listener.onFrame(NEIGHBOUR, block);
    };
    // Until the driver holds nothing: a lost event, or an event of bytes read before, never leaves
    // a backlog. A zero wait: the bytes are in the ring already.
    for (;;)
    {
        const int read = uart_read_bytes(PORT,
                                         m_readBuffer.data(),
                                         static_cast<std::uint32_t>(m_readBuffer.size()),
                                         0);
        if (read <= 0)
        {
            break;
        }
        m_decoder.feed(
            std::span<const std::uint8_t>(m_readBuffer).first(static_cast<std::size_t>(read)),
            give);
    }

    const TransportCounters decoded = m_decoder.counters();
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    m_counts.droppedCobs = decoded.droppedCobs;
    m_counts.droppedCrc = decoded.droppedCrc;
    m_counts.droppedOversize = decoded.droppedOversize;
    xSemaphoreGive(m_countsMutex);
}

void EspUartLink::addLostBytes()
{
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    ++m_counts.lostBytes;
    xSemaphoreGive(m_countsMutex);
}

void EspUartLink::addLineError()
{
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    ++m_counts.lineErrors;
    xSemaphoreGive(m_countsMutex);
}

} // namespace quadrille::datalink
