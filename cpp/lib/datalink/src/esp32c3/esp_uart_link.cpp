#include "datalink/esp32c3/esp_uart_link.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <driver/uart.h>
#include <driver/uhci.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <hal/dma_types.h>
#include <soc/gdma_struct.h>
#include <soc/uart_reg.h>
#include <soc/uart_struct.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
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

    /** @brief How long the task waits for a piece before it looks whether stop() asked it to end:
     *         the most stop() waits */
    constexpr TickType_t PIECE_WAIT = pdMS_TO_TICKS(20);

    /** @brief The waits with nothing received in the middle of a bulk payload after which its
     * sender is taken for restarted: what it sends next is read as encoded frames */
    constexpr std::uint32_t SILENT_WAITS = 2;

    /** @brief The clock of the UART, the one of APB */
    constexpr std::uint32_t UART_CLOCK_HZ = 80'000'000;
    /** @brief The highest rate uart_param_config() takes */
    constexpr std::uint32_t MAX_DRIVER_BAUD = 5'000'000;
    /** @brief The divider of the UART counts in sixteenths */
    constexpr unsigned DIVIDER_FRACTION_BITS = 4;

    /** @brief The silence of the line that ends a piece, in bits: above the pause between the
     * header of a bulk block and its payload, so that both follow each other in one piece; 48 us
     *         at 10.5 Mbaud */
    constexpr std::uint32_t IDLE_BITS = 500;

    /** @brief The bytes a descriptor of the DMA holds: the driver makes one descriptor per as many
     *         of the bytes it is told, and cuts the ring in as many pieces */
    constexpr std::size_t DESCRIPTOR_SIZE = 4000;

    /** @brief Set a baud rate that the driver refuses, to the nearest sixteenth of the divider */
    void setHighBaud(std::uint32_t baud)
    {
        const std::uint32_t divider =
            ((UART_CLOCK_HZ << DIVIDER_FRACTION_BITS) + (baud / 2U)) / baud;
        UART1.clk_div.div_int = divider >> DIVIDER_FRACTION_BITS;
        UART1.clk_div.div_frag = divider & ((1U << DIVIDER_FRACTION_BITS) - 1U);
        // The registers reach the core of the UART, on another clock, once asked.
        UART1.id.update = 1;
        while (UART1.id.update != 0U)
        {
        }
    }

    /** @brief The link that owns UART_NUM_1, while started */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): one link at a time
    std::atomic<const EspUartLink *> owner{nullptr};

    /** @brief The pieces read at once from which the line is busy: the task then pauses, so that it
     *         and the task of datalink wake once for several frames. A frame alone is given at
     *         once. */
    constexpr std::size_t BUSY_PIECES = 2;

    /** @brief The pause while the line is busy: 2 KB come meanwhile at 10.5 Mbaud, an eighth of the
     *         ring */
    constexpr TickType_t BUSY_PAUSE = pdMS_TO_TICKS(2);
} // namespace

EspUartLink::EspUartLink(std::uint32_t baud)
    : m_baud(baud),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer)),
      m_end(xSemaphoreCreateBinaryStatic(&m_endBuffer)),
      m_due(xSemaphoreCreateBinaryStatic(&m_dueBuffer)),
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

    // The task is parked: nothing else touches these until it is woken below.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    m_decoder = FramingDecoder{m_decoderBuffer};
    xSemaphoreGive(m_callMutex);
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    m_counts = {};
    xSemaphoreGive(m_countsMutex);
    m_ringFull.store(0);
    if (!setUp())
    {
        owner.store(nullptr);
        return StartResult::NO_CONTEXT;
    }
    xSemaphoreTake(m_sendMutex, portMAX_DELAY);
    m_framesQueued = 0;
    m_framesSent.store(0);
    m_started = true;
    xSemaphoreGive(m_sendMutex);

    m_serving.store(true);
    xTaskNotifyGive(m_task.load());
    return StartResult::OK;
}

bool EspUartLink::setUp()
{
    const uart_config_t config{
        .baud_rate = static_cast<int>(std::min(m_baud, MAX_DRIVER_BAUD)),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .rx_glitch_filt_thresh = 0,
        .source_clk = UART_SCLK_APB,
        .flags = {},
    };
    if (uart_param_config(PORT, &config) != ESP_OK ||
        uart_set_pin(PORT, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
    {
        return false;
    }
    if (m_baud > MAX_DRIVER_BAUD)
    {
        setHighBaud(m_baud);
    }
    uhci_controller_config_t controller{};
    controller.uart_port = PORT;
    controller.tx_trans_queue_depth = SEND_FRAMES;
    controller.max_transmit_size = framing::STREAM_FRAME_SIZE;
    controller.max_receive_internal_mem = RECEIVE_PIECES * DESCRIPTOR_SIZE;
    controller.dma_burst_size = 32; // NOLINT(*-magic-numbers): the largest that suits any buffer
    controller.rx_eof_flags.idle_eof = 1;
    if (uhci_new_controller(&controller, &m_controller) != ESP_OK)
    {
        m_controller = nullptr;
        return false;
    }
    // After the driver, which sets a shorter one.
    UART1.idle_conf.rx_idle_thrhd = IDLE_BITS;
    UART1.id.update = 1;
    while (UART1.id.update != 0U)
    {
    }
    const uhci_event_callbacks_t callbacks{.on_rx_trans_event = &EspUartLink::OnPieceReceived,
                                           .on_tx_trans_done = &EspUartLink::OnFrameSent};
    if (uhci_register_event_callbacks(m_controller, &callbacks, this) != ESP_OK ||
        !startReceiving())
    {
        tearDown();
        return false;
    }
    return true;
}

bool EspUartLink::startReceiving()
{
    if (uhci_start_receive_continuous(m_controller, m_ring.data(), m_ring.size()) != ESP_OK)
    {
        return false;
    }
    // The register of the channel holds the low bits of the address of the first descriptor, in the
    // internal RAM; the others follow it by their links, in a circle.
    constexpr std::uint32_t UHCI_TRIGGER = 2;
    constexpr std::uintptr_t RAM_BASE = 0x3FC0'0000;
    for (const auto &channel : GDMA.channel)
    {
        if (channel.in.in_peri_sel.sel == UHCI_TRIGGER && channel.in.in_link.addr != 0)
        {
            // An address read from a register is a number.
            // NOLINTNEXTLINE(*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
            m_next = reinterpret_cast<volatile dma_descriptor_align4_t *>(
                RAM_BASE | static_cast<std::uintptr_t>(channel.in.in_link.addr));
            m_last = m_next;
            while (m_last->next != m_next)
            {
                m_last = m_last->next;
            }
            return true;
        }
    }
    return false;
}

void EspUartLink::tearDown()
{
    uhci_stop_receive(m_controller);
    // The encoded frames queued go first: the driver is not given back with one in progress.
    constexpr int SEND_WAIT_MS = 100;
    uhci_wait_all_tx_transaction_done(m_controller, SEND_WAIT_MS);
    uhci_del_controller(m_controller);
    m_controller = nullptr;
}

void EspUartLink::stop()
{
    // From here, send() refuses: it never gives an encoded frame to the driver again. A send in
    // progress ends first, as it holds the mutex.
    xSemaphoreTake(m_sendMutex, portMAX_DELAY);
    const bool started = m_started;
    m_started = false;
    xSemaphoreGive(m_sendMutex);
    if (!started)
    {
        return;
    }
    // The task ends its reading of the piece in progress, then leaves: no call of the listener
    // runs after it gives m_end, and it reads the ring no more.
    m_serving.store(false);
    xSemaphoreTake(m_end, portMAX_DELAY);
    tearDown();
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);
    owner.store(nullptr);
}

void EspUartLink::receivePending()
{
}

AbsLink::SendResult EspUartLink::send(Neighbour /*to*/, std::span<const std::uint8_t> frame)
{
    xSemaphoreTake(m_sendMutex, portMAX_DELAY);
    SendResult result = SendResult::FAILED;
    if (m_started && m_framesQueued - m_framesSent.load() < SEND_FRAMES)
    {
        std::array<std::uint8_t, framing::STREAM_FRAME_SIZE> &encoded =
            m_encodedFrames.at(m_framesQueued % SEND_FRAMES);
        const std::size_t size = framing::encodeStreamFrame(frame, encoded);
        if (size != 0 && uhci_transmit(m_controller, encoded.data(), size) == ESP_OK)
        {
            ++m_framesQueued;
            result = SendResult::OK;
        }
    }
    xSemaphoreGive(m_sendMutex);
    return result;
}

AbsLink::SendResult EspUartLink::broadcast(std::span<const std::uint8_t> frame)
{
    return send(NEIGHBOUR, frame);
}

void EspUartLink::setBulkListener(AbsBulkListener *listener)
{
    m_bulkListener.store(listener, std::memory_order_release);
}

AbsLink::SendResult EspUartLink::sendBulk(Neighbour /*to*/, std::span<const std::uint8_t> /*block*/)
{
    return SendResult::FAILED;
}

AbsLink::SendResult EspUartLink::sendBulkAck(Neighbour to, std::span<const std::uint8_t> ack)
{
    return send(to, ack);
}

std::size_t EspUartLink::flush()
{
    return 0;
}

TransportCounters EspUartLink::counters() const
{
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    TransportCounters counts = m_counts;
    xSemaphoreGive(m_countsMutex);
    counts.lostBytes += m_ringFull.load();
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

bool EspUartLink::OnPieceReceived(uhci_controller_handle_t /*controller*/,
                                  const uhci_rx_event_data_t * /*event*/,
                                  void *link)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(static_cast<EspUartLink *>(link)->m_due, &woken);
    return woken == pdTRUE;
}

bool EspUartLink::OnFrameSent(uhci_controller_handle_t /*controller*/,
                              const uhci_tx_done_event_data_t * /*event*/,
                              void *link)
{
    static_cast<EspUartLink *>(link)->m_framesSent.fetch_add(1);
    return false;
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
    std::uint32_t silentWaits = 0;
    while (m_serving.load())
    {
        xSemaphoreTake(m_due, PIECE_WAIT);
        const std::size_t pieces = readPieces();
        if (pieces != 0)
        {
            silentWaits = 0;
            if (pieces >= BUSY_PIECES)
            {
                vTaskDelay(BUSY_PAUSE);
            }
            continue;
        }
        ++silentWaits;
        if (silentWaits >= SILENT_WAITS && m_decoder.isTakingRaw())
        {
            m_decoder.abandonRaw();
        }
    }
}

std::size_t EspUartLink::readPieces()
{
    // The DMA leaves a descriptor to the processor, with the size written, once its piece ends; it
    // is given back once read.
    std::size_t pieces = 0;
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    while (m_next->dw0.owner == DMA_DESCRIPTOR_BUFFER_OWNER_CPU)
    {
        ++pieces;
        if (m_last->dw0.owner == DMA_DESCRIPTOR_BUFFER_OWNER_CPU)
        {
            // Written again since it was read: the DMA went round, and the order is lost.
            m_ringFull.fetch_add(1);
            m_decoder.abandonRaw();
            uhci_stop_receive(m_controller);
            if (!startReceiving())
            {
                break; // never: it started before, with the same ring
            }
            continue;
        }
        std::atomic_signal_fence(std::memory_order_acquire); // the bytes, after the owner
        const std::span<const std::uint8_t> piece{static_cast<const std::uint8_t *>(m_next->buffer),
                                                  m_next->dw0.length};
        read(piece);
        std::atomic_signal_fence(std::memory_order_release);
        m_next->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        m_last = m_next;
        m_next = m_next->next;
    }
    if (pieces != 0)
    {
        countLineFlags();
    }
    xSemaphoreGive(m_callMutex);
    return pieces;
}

void EspUartLink::read(std::span<const std::uint8_t> piece)
{
    m_decoder.feed(
        piece,
        [this](std::span<const std::uint8_t> decoded) { give(decoded); },
        [this] {
            AbsBulkListener *const bulk = m_bulkListener.load(std::memory_order_acquire);
            if (bulk != nullptr)
            {
                bulk->onBulkPayload();
            }
        });
}

void EspUartLink::give(std::span<const std::uint8_t> decoded)
{
    if (!codec::isOfBulkLane(decoded))
    {
        if (m_listener != nullptr)
        {
            m_listener->onFrame(NEIGHBOUR, decoded);
        }
        return;
    }
    AbsBulkListener *const bulk = m_bulkListener.load(std::memory_order_acquire);
    if (decoded.front() == static_cast<std::uint8_t>(LinkKind::BULK_ACK))
    {
        if (bulk != nullptr)
        {
            bulk->onBulkAck(NEIGHBOUR, decoded);
        }
        return;
    }
    // The payload follows, taken or not: skipped, it is not read as encoded frames.
    const std::optional<BulkHeader> header = codec::decodeBulkHeader(decoded);
    if (header.has_value())
    {
        m_decoder.takeRaw(header->size,
                          bulk == nullptr ? std::span<std::uint8_t>{}
                                          : bulk->onBulkHeader(NEIGHBOUR, decoded));
    }
}

void EspUartLink::countLineFlags()
{
    const std::uint32_t raised = UART1.int_raw.val;
    const bool hasLineError = (raised & (UART_FRM_ERR_INT_RAW | UART_PARITY_ERR_INT_RAW)) != 0U;
    const bool hasOverflow = (raised & UART_RXFIFO_OVF_INT_RAW) != 0U;
    // The clear register has the bits of the raw one.
    UART1.int_clr.val =
        raised & (UART_FRM_ERR_INT_RAW | UART_PARITY_ERR_INT_RAW | UART_RXFIFO_OVF_INT_RAW);
    const TransportCounters decoded = m_decoder.counters();
    xSemaphoreTake(m_countsMutex, portMAX_DELAY);
    m_counts.droppedCobs = decoded.droppedCobs;
    m_counts.droppedCrc = decoded.droppedCrc;
    m_counts.droppedOversize = decoded.droppedOversize;
    m_counts.lineErrors += hasLineError ? 1U : 0U;
    m_counts.lostBytes += hasOverflow ? 1U : 0U;
    xSemaphoreGive(m_countsMutex);
}

} // namespace quadrille::datalink
