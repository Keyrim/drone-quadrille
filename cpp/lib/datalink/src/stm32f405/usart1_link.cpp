#include "datalink/stm32f405/usart1_link.hpp"

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"
#include "uart/utilities/ring_read.hpp"
#include "uart/utilities/usart_divider.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <semphr.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_dma.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_usart.h>
#include <task.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

namespace
{

    /** @brief The priority of the receive task: below the tasks of the clocks, above the task of
     *         datalink, so that it is never late behind its work */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 2U;

    /** @brief The one neighbour of the line */
    constexpr Neighbour NEIGHBOUR = 0;

    /** @brief The value of PPRE2 from which APB2 is divided: 0b100, divided by 2 */
    constexpr std::uint32_t PPRE2_FIRST_DIVIDER = 4U;

    /** @brief The pins of USART1 on GPIOB: TX, then RX */
    constexpr std::array<std::uint32_t, 2> PINS{LL_GPIO_PIN_6, LL_GPIO_PIN_7};

    /** @brief The interrupts of the link */
    constexpr std::array<IRQn_Type, 3> INTERRUPTS{
        USART1_IRQn, DMA2_Stream2_IRQn, DMA2_Stream7_IRQn};

    /** @brief The stream of DMA 2 that receives, on its channel 4, USART1_RX */
    constexpr std::uint32_t RECEIVE_STREAM = LL_DMA_STREAM_2;

    /** @brief The stream of DMA 2 that sends, on its channel 4, USART1_TX */
    constexpr std::uint32_t SEND_STREAM = LL_DMA_STREAM_7;

    /** @brief The most bytes a stream moves in one transfer: NDTR has 16 bits */
    constexpr std::size_t MAX_TRANSFER = 0xFFFF;

    static_assert(Usart1Link::RECEIVE_RING_SIZE <= MAX_TRANSFER &&
                      Usart1Link::SEND_RING_SIZE <= MAX_TRANSFER,
                  "a ring is moved by one transfer of the DMA at most");

    /** @brief The link the interrupts of USART1 and of its streams are given to, while started */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): reached by the interrupts
    Usart1Link *interruptTarget = nullptr;

    // The addresses of the peripherals, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief USART1, the UART of the link */
    USART_TypeDef *usart1()
    {
        return USART1;
    }

    /** @brief DMA 2, whose streams 2 and 7 serve USART1 */
    DMA_TypeDef *dma2()
    {
        return DMA2;
    }

    /** @brief GPIOB, the port of the pins of USART1 */
    GPIO_TypeDef *gpiob()
    {
        return GPIOB;
    }

    /** @brief Get the frequency of APB2, the clock of USART1, from the clocks of the chip */
    std::uint32_t apb2ClockHz()
    {
        const std::uint32_t ppre2 = (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
        if (ppre2 < PPRE2_FIRST_DIVIDER)
        {
            return SystemCoreClock;
        }
        // AHB, at SystemCoreClock, divided by 2^(ppre2 - 3) (RM0090, 7.3.3).
        return SystemCoreClock >> (ppre2 - PPRE2_FIRST_DIVIDER + 1U);
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief Get the address of bytes, as the registers of the DMA take it */
    std::uint32_t addressOf(const std::uint8_t *bytes)
    {
        // An address is 32 bits on the STM32.
        // NOLINTNEXTLINE(*-pro-type-reinterpret-cast): the DMA takes an address as a number
        return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(bytes));
    }

    /** @brief Disable a stream of DMA 2, and wait until it is off */
    void disableStream(std::uint32_t stream)
    {
        LL_DMA_DisableStream(dma2(), stream);
        // The stream ends the transfer in progress first: it may be set up once EN reads 0
        // (RM0090, 10.3.17).
        while (LL_DMA_IsEnabledStream(dma2(), stream) != 0U)
        {
        }
    }

    /** @brief Clear every flag of the receive stream; set, they would hold its next start */
    void clearReceiveStreamFlags()
    {
        LL_DMA_ClearFlag_HT2(dma2());
        LL_DMA_ClearFlag_TC2(dma2());
        LL_DMA_ClearFlag_TE2(dma2());
        LL_DMA_ClearFlag_DME2(dma2());
        LL_DMA_ClearFlag_FE2(dma2());
    }

    /** @brief Clear every flag of the send stream; set, they would hold its next start */
    void clearSendStreamFlags()
    {
        LL_DMA_ClearFlag_HT7(dma2());
        LL_DMA_ClearFlag_TC7(dma2());
        LL_DMA_ClearFlag_TE7(dma2());
        LL_DMA_ClearFlag_DME7(dma2());
        LL_DMA_ClearFlag_FE7(dma2());
    }

    /** @brief Put PB6 and PB7 on USART1: alternate function 7, the line idle high when free */
    void setUpPins()
    {
        for (const std::uint32_t pin : PINS)
        {
            LL_GPIO_SetAFPin_0_7(gpiob(), pin, LL_GPIO_AF_7);
            LL_GPIO_SetPinSpeed(gpiob(), pin, LL_GPIO_SPEED_FREQ_HIGH);
            LL_GPIO_SetPinOutputType(gpiob(), pin, LL_GPIO_OUTPUT_PUSHPULL);
            LL_GPIO_SetPinPull(gpiob(), pin, LL_GPIO_PULL_UP);
            LL_GPIO_SetPinMode(gpiob(), pin, LL_GPIO_MODE_ALTERNATE);
        }
    }

    /** @brief Set USART1 up, left disabled: 8N1, no flow control, oversampling by 16 */
    void setUpUsart(std::uint32_t baud)
    {
        LL_USART_Disable(usart1());
        LL_USART_ConfigCharacter(usart1(),
                                 LL_USART_DATAWIDTH_8B,
                                 LL_USART_PARITY_NONE,
                                 LL_USART_STOPBITS_1);
        LL_USART_ConfigAsyncMode(usart1());
        LL_USART_SetHWFlowCtrl(usart1(), LL_USART_HWCONTROL_NONE);
        LL_USART_SetOverSampling(usart1(), LL_USART_OVERSAMPLING_16);
        LL_USART_SetTransferDirection(usart1(), LL_USART_DIRECTION_TX_RX);
        usart1()->BRR = uart::usart::divider(apb2ClockHz(), baud);
        // The flags left by a run before: a read of SR then of DR clears them all (RM0090, 30.6.1).
        LL_USART_ClearFlag_ORE(usart1());
    }

    /**
     * @brief Set a stream of DMA 2 up for USART1, left disabled: channel 4, one byte at a time,
     *        between DR and the memory, in direct mode
     * @param stream The stream
     * @param direction The direction of the transfers
     * @param mode Circular or normal
     * @param priority The priority of the stream against the others of DMA 2
     */
    void setUpStream(std::uint32_t stream,
                     std::uint32_t direction,
                     std::uint32_t mode,
                     std::uint32_t priority)
    {
        disableStream(stream);
        LL_DMA_SetChannelSelection(dma2(), stream, LL_DMA_CHANNEL_4);
        LL_DMA_SetDataTransferDirection(dma2(), stream, direction);
        LL_DMA_SetMode(dma2(), stream, mode);
        LL_DMA_SetStreamPriorityLevel(dma2(), stream, priority);
        LL_DMA_SetPeriphIncMode(dma2(), stream, LL_DMA_PERIPH_NOINCREMENT);
        LL_DMA_SetMemoryIncMode(dma2(), stream, LL_DMA_MEMORY_INCREMENT);
        LL_DMA_SetPeriphSize(dma2(), stream, LL_DMA_PDATAALIGN_BYTE);
        LL_DMA_SetMemorySize(dma2(), stream, LL_DMA_MDATAALIGN_BYTE);
        LL_DMA_DisableFifoMode(dma2(), stream);
        LL_DMA_SetPeriphAddress(dma2(), stream, LL_USART_DMA_GetRegAddr(usart1()));
    }

    /** @brief Set the receive stream up and start it: the ring, in a circle, from its start */
    void startReceiveStream(std::span<std::uint8_t> ring)
    {
        // Above the send stream: a byte received late is lost, a byte sent late only waits.
        setUpStream(RECEIVE_STREAM,
                    LL_DMA_DIRECTION_PERIPH_TO_MEMORY,
                    LL_DMA_MODE_CIRCULAR,
                    LL_DMA_PRIORITY_VERYHIGH);
        clearReceiveStreamFlags();
        LL_DMA_SetMemoryAddress(dma2(), RECEIVE_STREAM, addressOf(ring.data()));
        LL_DMA_SetDataLength(dma2(), RECEIVE_STREAM, ring.size());
        LL_DMA_EnableIT_HT(dma2(), RECEIVE_STREAM);
        LL_DMA_EnableIT_TC(dma2(), RECEIVE_STREAM);
        LL_DMA_EnableStream(dma2(), RECEIVE_STREAM);
    }

    /** @brief Set the send stream up, left disabled until a run of the send ring */
    void setUpSendStream()
    {
        setUpStream(SEND_STREAM,
                    LL_DMA_DIRECTION_MEMORY_TO_PERIPH,
                    LL_DMA_MODE_NORMAL,
                    LL_DMA_PRIORITY_HIGH);
        clearSendStreamFlags();
        LL_DMA_EnableIT_TC(dma2(), SEND_STREAM);
        LL_DMA_EnableIT_TE(dma2(), SEND_STREAM);
    }

} // namespace

Usart1Link::Usart1Link(std::uint32_t baud)
    : m_baud(baud),
      m_callMutex(xSemaphoreCreateMutexStatic(&m_callMutexBuffer))
{
}

Usart1Link::StartResult Usart1Link::start(AbsLinkListener &listener)
{
    // One link of USART1 at once: its interrupts reach one object.
    taskENTER_CRITICAL();
    const bool taken = interruptTarget != nullptr;
    if (!taken)
    {
        interruptTarget = this;
    }
    taskEXIT_CRITICAL();
    if (taken)
    {
        return StartResult::NO_CONTEXT;
    }

    if (m_task == nullptr)
    {
        m_task = xTaskCreateStatic(&Usart1Link::TaskEntry,
                                   "usart1",
                                   STACK_DEPTH,
                                   this,
                                   TASK_PRIORITY,
                                   m_stack.data(),
                                   &m_taskBuffer);
        if (m_task == nullptr)
        {
            taskENTER_CRITICAL();
            interruptTarget = nullptr;
            taskEXIT_CRITICAL();
            return StartResult::NO_CONTEXT;
        }
    }

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB | LL_AHB1_GRP1_PERIPH_DMA2);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_USART1);
    setUpPins();
    setUpUsart(m_baud);
    setUpSendStream();
    startReceiveStream(m_receiveRing);

    // The task reads from the start of the ring, which the DMA writes from its start, with a
    // decoder that holds nothing of a run before.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = &listener;
    m_readPosition = 0;
    m_decoder = FramingDecoder{m_decoderBuffer};
    xSemaphoreGive(m_callMutex);

    taskENTER_CRITICAL();
    m_counts = {};
    m_started = true;
    taskEXIT_CRITICAL();

    LL_USART_EnableDMAReq_RX(usart1());
    LL_USART_EnableDMAReq_TX(usart1());
    // With the DMA, the overrun, framing and noise errors interrupt only through EIE
    // (RM0090, 30.6.6).
    LL_USART_EnableIT_ERROR(usart1());
    LL_USART_EnableIT_IDLE(usart1());
    LL_USART_Enable(usart1());
    for (const IRQn_Type interrupt : INTERRUPTS)
    {
        NVIC_SetPriority(interrupt, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
        NVIC_ClearPendingIRQ(interrupt);
        NVIC_EnableIRQ(interrupt);
    }
    return StartResult::OK;
}

void Usart1Link::stop()
{
    // From here, send() refuses: it never starts the DMA again.
    taskENTER_CRITICAL();
    const bool started = m_started;
    m_started = false;
    taskEXIT_CRITICAL();
    if (!started)
    {
        return;
    }

    for (const IRQn_Type interrupt : INTERRUPTS)
    {
        NVIC_DisableIRQ(interrupt);
    }
    LL_USART_DisableIT_IDLE(usart1());
    LL_USART_DisableIT_ERROR(usart1());
    disableStream(RECEIVE_STREAM);
    disableStream(SEND_STREAM);
    LL_USART_DisableDMAReq_RX(usart1());
    LL_USART_DisableDMAReq_TX(usart1());
    LL_USART_Disable(usart1());

    // Waits for a read of the ring in progress: the task holds the mutex during it.
    xSemaphoreTake(m_callMutex, portMAX_DELAY);
    m_listener = nullptr;
    xSemaphoreGive(m_callMutex);

    taskENTER_CRITICAL();
    m_sendRing.consume(m_sendRing.size());
    m_sendRunSize = 0;
    interruptTarget = nullptr;
    taskEXIT_CRITICAL();
}

AbsLink::SendResult Usart1Link::send(Neighbour /*to*/, std::span<const std::uint8_t> block)
{
    const std::size_t size = framing::encodeStreamFrame(block, m_frame);
    if (size == 0)
    {
        return SendResult::FAILED;
    }
    const std::span<const std::uint8_t> frame = std::span<const std::uint8_t>(m_frame).first(size);

    bool pushed = false;
    taskENTER_CRITICAL();
    if (m_started)
    {
        pushed = m_sendRing.push(frame);
        if (pushed && m_sendRunSize == 0)
        {
            startSendRun();
        }
    }
    taskEXIT_CRITICAL();
    return pushed ? SendResult::OK : SendResult::FAILED;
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
    const TransportCounters counts = m_counts;
    taskEXIT_CRITICAL();
    return counts;
}

std::uint32_t Usart1Link::minimumFreeStackWords() const
{
    if (m_task == nullptr)
    {
        return 0;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(m_task));
}

void Usart1Link::onUsartInterrupt()
{
    constexpr std::uint32_t ERRORS = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    const std::uint32_t status = usart1()->SR;
    if ((status & (ERRORS | USART_SR_IDLE)) == 0U)
    {
        return;
    }
    // SR, read above, then DR clears them (RM0090, 30.6.1). The DMA took the byte of DR as soon as
    // it came: the read takes none from it, but one that would end between the two reads.
    static_cast<void>(LL_USART_ReceiveData8(usart1()));
    if ((status & ERRORS) != 0U)
    {
        const UBaseType_t interruptMask = taskENTER_CRITICAL_FROM_ISR();
        if ((status & USART_SR_ORE) != 0U)
        {
            ++m_counts.lostBytes;
        }
        if ((status & (USART_SR_FE | USART_SR_NE)) != 0U)
        {
            ++m_counts.lineErrors;
        }
        taskEXIT_CRITICAL_FROM_ISR(interruptMask);
    }
    if ((status & USART_SR_IDLE) != 0U)
    {
        // The line went quiet: the bytes since the last half of the ring are read now, not at the
        // next half.
        notifyFromInterrupt();
    }
}

void Usart1Link::onReceiveDmaInterrupt()
{
    LL_DMA_ClearFlag_HT2(dma2());
    LL_DMA_ClearFlag_TC2(dma2());
    notifyFromInterrupt();
}

void Usart1Link::onSendDmaInterrupt()
{
    if (LL_DMA_IsActiveFlag_TC7(dma2()) == 0U && LL_DMA_IsActiveFlag_TE7(dma2()) == 0U)
    {
        return;
    }
    LL_DMA_ClearFlag_TC7(dma2());
    LL_DMA_ClearFlag_TE7(dma2());
    // A run that failed on the bus is dropped as a run sent: the link layer sends its blocks
    // again.
    const UBaseType_t interruptMask = taskENTER_CRITICAL_FROM_ISR();
    m_sendRing.consume(m_sendRunSize);
    startSendRun();
    taskEXIT_CRITICAL_FROM_ISR(interruptMask);
}

void Usart1Link::TaskEntry(void *link)
{
    static_cast<Usart1Link *>(link)->run();
}

void Usart1Link::run()
{
    for (;;)
    {
        // Notifications that came before this one make this one read; one during the read stays
        // pending and makes the next.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(m_callMutex, portMAX_DELAY);
        if (m_listener != nullptr)
        {
            readReceived(*m_listener);
        }
        xSemaphoreGive(m_callMutex);
    }
}

void Usart1Link::readReceived(AbsLinkListener &listener)
{
    // NDTR counts down from the size of the ring, and takes it again at the end of each lap: read
    // as 0 in between, it is the end of the ring, so its start.
    const std::size_t position =
        (RECEIVE_RING_SIZE - LL_DMA_GetDataLength(dma2(), RECEIVE_STREAM)) % RECEIVE_RING_SIZE;
    // The ring is read after the count: neither the compiler nor the core reads it before.
    __DMB();
    const uart::ring::Pieces pieces = uart::ring::received(m_receiveRing, m_readPosition, position);
    const auto give = [&listener](std::span<const std::uint8_t> block) {
        listener.onFrame(NEIGHBOUR, block);
    };
    m_decoder.feed(pieces.first, give);
    m_decoder.feed(pieces.second, give);
    m_readPosition = position;

    const TransportCounters decoded = m_decoder.counters();
    taskENTER_CRITICAL();
    m_counts.droppedCobs = decoded.droppedCobs;
    m_counts.droppedCrc = decoded.droppedCrc;
    m_counts.droppedOversize = decoded.droppedOversize;
    taskEXIT_CRITICAL();
}

void Usart1Link::notifyFromInterrupt()
{
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(m_task, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void Usart1Link::startSendRun()
{
    const std::span<const std::uint8_t> run = m_sendRing.oldest();
    m_sendRunSize = run.size();
    if (run.empty())
    {
        return;
    }
    clearSendStreamFlags();
    LL_DMA_SetMemoryAddress(dma2(), SEND_STREAM, addressOf(run.data()));
    LL_DMA_SetDataLength(dma2(), SEND_STREAM, run.size());
    // The bytes of the run are in memory before the DMA reads them.
    __DMB();
    LL_DMA_EnableStream(dma2(), SEND_STREAM);
}

} // namespace quadrille::datalink

// The interrupts, in the vector table of the node.
// NOLINTBEGIN(readability-identifier-naming): the names of CMSIS

/** @brief The interrupt of USART1 */
extern "C" void USART1_IRQHandler()
{
    if (quadrille::datalink::interruptTarget != nullptr)
    {
        quadrille::datalink::interruptTarget->onUsartInterrupt();
    }
}

/** @brief The interrupt of DMA 2 stream 2, which receives */
extern "C" void DMA2_Stream2_IRQHandler()
{
    if (quadrille::datalink::interruptTarget != nullptr)
    {
        quadrille::datalink::interruptTarget->onReceiveDmaInterrupt();
    }
}

/** @brief The interrupt of DMA 2 stream 7, which sends */
extern "C" void DMA2_Stream7_IRQHandler()
{
    if (quadrille::datalink::interruptTarget != nullptr)
    {
        quadrille::datalink::interruptTarget->onSendDmaInterrupt();
    }
}

// NOLINTEND(readability-identifier-naming)
