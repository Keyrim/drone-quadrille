#include "uart/stm32f405/usart_port.hpp"

#include "chip/stm32f405/apb_clocks.hpp"
#include "chip/stm32f405/dma_address.hpp"
#include "uart/models/uart_counters.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/utilities/ring_read.hpp"
#include "uart/utilities/usart_divider.hpp"
#include "usart_resources.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_dma.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_usart.h>
#include <task.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::uart
{

namespace
{

    /** @brief The streams whose flags are in LISR and LIFCR, the low registers of a DMA, from
     *         stream 0; those of the others are in HISR and HIFCR, from stream 4 */
    constexpr std::uint32_t STREAMS_PER_FLAG_REGISTER = 4U;

    /** @brief Where the flags of a stream start in its flag registers, by its place among the
     *         streams of the register (RM0090, 10.5.1 to 10.5.4) */
    constexpr std::array<std::uint32_t, STREAMS_PER_FLAG_REGISTER> FLAG_OFFSETS{0U, 6U, 16U, 22U};

    /** @brief A flag of a stream, at its place for stream 0: the transfer is complete */
    constexpr std::uint32_t TRANSFER_COMPLETE = DMA_LISR_TCIF0;

    /** @brief A flag of a stream, at its place for stream 0: half of the transfer is done */
    constexpr std::uint32_t HALF_TRANSFER = DMA_LISR_HTIF0;

    /** @brief A flag of a stream, at its place for stream 0: the transfer failed on the bus */
    constexpr std::uint32_t TRANSFER_ERROR = DMA_LISR_TEIF0;

    /** @brief Every flag of a stream, at its place for stream 0: those above, the direct mode
     *         error and the FIFO error */
    constexpr std::uint32_t ALL_FLAGS =
        TRANSFER_COMPLETE | HALF_TRANSFER | TRANSFER_ERROR | DMA_LISR_DMEIF0 | DMA_LISR_FEIF0;

    /** @brief The ports the interrupts of each USART and of its streams are given to, while
     *         started; by UsartId */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): reached by the interrupts
    std::array<UsartPort *, USART_COUNT> interruptTargets{};

    /** @brief Get the place of a USART in the tables indexed by UsartId */
    std::size_t indexOf(UsartId id)
    {
        return static_cast<std::size_t>(id);
    }

    // The peripherals at the addresses of the resources, from CMSIS.
    // NOLINTBEGIN(*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief The registers of the USART */
    USART_TypeDef *usartOf(const UsartResources &resources)
    {
        return reinterpret_cast<USART_TypeDef *>(resources.usart);
    }

    /** @brief The registers of the DMA of its streams */
    DMA_TypeDef *dmaOf(const UsartResources &resources)
    {
        return reinterpret_cast<DMA_TypeDef *>(resources.dma);
    }

    /** @brief The registers of the port of its pins */
    GPIO_TypeDef *gpioOf(const UsartResources &resources)
    {
        return reinterpret_cast<GPIO_TypeDef *>(resources.gpio);
    }

    // NOLINTEND(*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /**
     * @brief Get flags of a stream at their place in its flag registers
     * @param stream The stream, LL_DMA_STREAM_0 to LL_DMA_STREAM_7
     * @param flags The flags, at their place for stream 0
     */
    std::uint32_t flagsOf(std::uint32_t stream, std::uint32_t flags)
    {
        return flags << FLAG_OFFSETS[stream % STREAMS_PER_FLAG_REGISTER];
    }

    /**
     * @brief Clear flags of a stream; set, they would hold its next start
     * @param dma The DMA of the stream
     * @param stream The stream, LL_DMA_STREAM_0 to LL_DMA_STREAM_7
     * @param flags The flags, at their place for stream 0
     */
    void clearFlags(DMA_TypeDef *dma, std::uint32_t stream, std::uint32_t flags)
    {
        if (stream < STREAMS_PER_FLAG_REGISTER)
        {
            dma->LIFCR = flagsOf(stream, flags);
        }
        else
        {
            dma->HIFCR = flagsOf(stream, flags);
        }
    }

    /**
     * @brief Tell whether a flag of a stream is set
     * @param dma The DMA of the stream
     * @param stream The stream, LL_DMA_STREAM_0 to LL_DMA_STREAM_7
     * @param flags The flags, at their place for stream 0
     * @return true when one of them at least is set
     */
    bool isAnyFlagSet(const DMA_TypeDef *dma, std::uint32_t stream, std::uint32_t flags)
    {
        const std::uint32_t status = stream < STREAMS_PER_FLAG_REGISTER ? dma->LISR : dma->HISR;
        return (status & flagsOf(stream, flags)) != 0U;
    }

    /** @brief Disable a stream, and wait until it is off */
    void disableStream(DMA_TypeDef *dma, std::uint32_t stream)
    {
        LL_DMA_DisableStream(dma, stream);
        // The stream ends the transfer in progress first: it may be set up once EN reads 0
        // (RM0090, 10.3.17).
        while (LL_DMA_IsEnabledStream(dma, stream) != 0U)
        {
        }
    }

    /** @brief Start the clock of the USART, on its bus */
    void enableUsartClock(const UsartResources &resources)
    {
        if (resources.bus == chip::ApbBus::APB1)
        {
            LL_APB1_GRP1_EnableClock(resources.usartClock);
        }
        else
        {
            LL_APB2_GRP1_EnableClock(resources.usartClock);
        }
    }

    /** @brief Put a pin on the USART: its alternate function, the line idle high when free */
    void setUpPin(const UsartResources &resources, std::uint32_t pin)
    {
        GPIO_TypeDef *gpio = gpioOf(resources);
        // AFRL holds the alternate functions of the pins 0 to 7, AFRH those of 8 to 15.
        if (pin <= LL_GPIO_PIN_7)
        {
            LL_GPIO_SetAFPin_0_7(gpio, pin, resources.alternate);
        }
        else
        {
            LL_GPIO_SetAFPin_8_15(gpio, pin, resources.alternate);
        }
        LL_GPIO_SetPinSpeed(gpio, pin, LL_GPIO_SPEED_FREQ_HIGH);
        LL_GPIO_SetPinOutputType(gpio, pin, LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinPull(gpio, pin, LL_GPIO_PULL_UP);
        LL_GPIO_SetPinMode(gpio, pin, LL_GPIO_MODE_ALTERNATE);
    }

    /**
     * @brief Set the USART up, left disabled: 8N1, no flow control, oversampling by 16, or by 8 for
     *        a baud rate above a sixteenth of its clock
     * @param resources The USART
     * @param baud The baud rate of the line
     * @param sends Whether it sends too, or only receives
     */
    void setUpUsart(const UsartResources &resources, std::uint32_t baud, bool sends)
    {
        LL_USART_Disable(usartOf(resources));
        LL_USART_ConfigCharacter(usartOf(resources),
                                 LL_USART_DATAWIDTH_8B,
                                 LL_USART_PARITY_NONE,
                                 LL_USART_STOPBITS_1);
        LL_USART_ConfigAsyncMode(usartOf(resources));
        LL_USART_SetHWFlowCtrl(usartOf(resources), LL_USART_HWCONTROL_NONE);
        const usart::LineRate rate = usart::lineRate(chip::apbClockHz(resources.bus), baud);
        LL_USART_SetOverSampling(usartOf(resources),
                                 rate.oversamplesBy8 ? LL_USART_OVERSAMPLING_8
                                                     : LL_USART_OVERSAMPLING_16);
        LL_USART_SetTransferDirection(usartOf(resources),
                                      sends ? LL_USART_DIRECTION_TX_RX : LL_USART_DIRECTION_RX);
        usartOf(resources)->BRR = rate.brr;
        // The flags left by a run before: a read of SR then of DR clears them all (RM0090, 30.6.1).
        LL_USART_ClearFlag_ORE(usartOf(resources));
    }

    /**
     * @brief Set a stream up for the USART, left disabled: its channel, one byte at a time,
     *        between DR and the memory, in direct mode
     * @param resources The USART
     * @param stream The stream
     * @param direction The direction of the transfers
     * @param mode Circular or normal
     * @param priority The priority of the stream against the others of its DMA
     */
    void setUpStream(const UsartResources &resources,
                     std::uint32_t stream,
                     std::uint32_t direction,
                     std::uint32_t mode,
                     std::uint32_t priority)
    {
        DMA_TypeDef *dma = dmaOf(resources);
        disableStream(dma, stream);
        LL_DMA_SetChannelSelection(dma, stream, resources.channel);
        LL_DMA_SetDataTransferDirection(dma, stream, direction);
        LL_DMA_SetMode(dma, stream, mode);
        LL_DMA_SetStreamPriorityLevel(dma, stream, priority);
        LL_DMA_SetPeriphIncMode(dma, stream, LL_DMA_PERIPH_NOINCREMENT);
        LL_DMA_SetMemoryIncMode(dma, stream, LL_DMA_MEMORY_INCREMENT);
        LL_DMA_SetPeriphSize(dma, stream, LL_DMA_PDATAALIGN_BYTE);
        LL_DMA_SetMemorySize(dma, stream, LL_DMA_MDATAALIGN_BYTE);
        LL_DMA_DisableFifoMode(dma, stream);
        LL_DMA_SetPeriphAddress(dma, stream, LL_USART_DMA_GetRegAddr(usartOf(resources)));
    }

    /** @brief Set the receive stream up and start it: the ring, in a circle, from its start */
    void startReceiveStream(const UsartResources &resources, std::span<std::uint8_t> ring)
    {
        DMA_TypeDef *dma = dmaOf(resources);
        // Above the send stream: a byte received late is lost, a byte sent late only waits.
        setUpStream(resources,
                    resources.receiveStream,
                    LL_DMA_DIRECTION_PERIPH_TO_MEMORY,
                    LL_DMA_MODE_CIRCULAR,
                    LL_DMA_PRIORITY_VERYHIGH);
        clearFlags(dma, resources.receiveStream, ALL_FLAGS);
        LL_DMA_SetMemoryAddress(dma, resources.receiveStream, chip::dmaAddressOf(ring.data()));
        LL_DMA_SetDataLength(dma, resources.receiveStream, ring.size());
        LL_DMA_EnableIT_HT(dma, resources.receiveStream);
        LL_DMA_EnableIT_TC(dma, resources.receiveStream);
        LL_DMA_EnableStream(dma, resources.receiveStream);
    }

    /** @brief Set the send stream up, left disabled until a run of the send ring */
    void setUpSendStream(const UsartResources &resources)
    {
        DMA_TypeDef *dma = dmaOf(resources);
        setUpStream(resources,
                    resources.sendStream,
                    LL_DMA_DIRECTION_MEMORY_TO_PERIPH,
                    LL_DMA_MODE_NORMAL,
                    LL_DMA_PRIORITY_HIGH);
        clearFlags(dma, resources.sendStream, ALL_FLAGS);
        LL_DMA_EnableIT_TC(dma, resources.sendStream);
        LL_DMA_EnableIT_TE(dma, resources.sendStream);
    }

    /** @brief Enable an interrupt of the port, at the priority of the most urgent that may call
     *         FreeRTOS */
    void enableInterrupt(IRQn_Type interrupt)
    {
        NVIC_SetPriority(interrupt, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
        NVIC_ClearPendingIRQ(interrupt);
        NVIC_EnableIRQ(interrupt);
    }

    /**
     * @brief Give an interrupt to the port started on a USART, if any
     * @param id The USART
     * @param handler The handler of the port that takes it
     */
    void dispatch(UsartId id, void (UsartPort::*handler)())
    {
        UsartPort *port = interruptTargets[indexOf(id)];
        if (port != nullptr)
        {
            (port->*handler)();
        }
    }

} // namespace

UsartPort::UsartPort(UsartId id,
                     std::uint32_t baud,
                     std::span<std::uint8_t> receiveRing,
                     std::span<std::uint8_t> sendRing)
    : m_id(id),
      m_resources(usart::resourcesOf(id)),
      m_baud(baud),
      m_receiveRing(receiveRing.first(std::min(receiveRing.size(), MAX_RING_SIZE))),
      m_sends(!sendRing.empty()),
      m_sendQueue(sendRing.first(std::min(sendRing.size(), MAX_RING_SIZE)))
{
}

UsartPort::StartResult UsartPort::start(AbsUartListener &listener)
{
    // One port of a USART at once: its interrupts reach one object.
    taskENTER_CRITICAL();
    const bool taken = interruptTargets[indexOf(m_id)] != nullptr;
    if (!taken)
    {
        interruptTargets[indexOf(m_id)] = this;
    }
    taskEXIT_CRITICAL();
    if (taken)
    {
        return StartResult::BUSY;
    }

    LL_AHB1_GRP1_EnableClock(m_resources.gpioClock | m_resources.dmaClock);
    enableUsartClock(m_resources);
    if (m_sends)
    {
        setUpPin(m_resources, m_resources.txPin);
    }
    setUpPin(m_resources, m_resources.rxPin);
    setUpUsart(m_resources, m_baud, m_sends);
    if (m_sends)
    {
        setUpSendStream(m_resources);
    }
    startReceiveStream(m_resources, m_receiveRing);

    // The user reads from the start of the ring, which the DMA writes from its start.
    m_listener = &listener;
    m_readPosition = 0;
    // The marks of a run before: its interrupts are off.
    static_cast<void>(m_lapWatch.takeLapped());

    taskENTER_CRITICAL();
    m_counts = {};
    m_started = true;
    taskEXIT_CRITICAL();

    LL_USART_EnableDMAReq_RX(usartOf(m_resources));
    if (m_sends)
    {
        LL_USART_EnableDMAReq_TX(usartOf(m_resources));
    }
    // With the DMA, the overrun, framing and noise errors interrupt only through EIE
    // (RM0090, 30.6.6).
    LL_USART_EnableIT_ERROR(usartOf(m_resources));
    LL_USART_EnableIT_IDLE(usartOf(m_resources));
    LL_USART_Enable(usartOf(m_resources));
    enableInterrupt(m_resources.usartInterrupt);
    enableInterrupt(m_resources.receiveInterrupt);
    if (m_sends)
    {
        enableInterrupt(m_resources.sendInterrupt);
    }
    return StartResult::OK;
}

void UsartPort::stop()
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

    NVIC_DisableIRQ(m_resources.usartInterrupt);
    NVIC_DisableIRQ(m_resources.receiveInterrupt);
    if (m_sends)
    {
        NVIC_DisableIRQ(m_resources.sendInterrupt);
    }
    LL_USART_DisableIT_IDLE(usartOf(m_resources));
    LL_USART_DisableIT_ERROR(usartOf(m_resources));
    disableStream(dmaOf(m_resources), m_resources.receiveStream);
    if (m_sends)
    {
        disableStream(dmaOf(m_resources), m_resources.sendStream);
    }
    LL_USART_DisableDMAReq_RX(usartOf(m_resources));
    if (m_sends)
    {
        LL_USART_DisableDMAReq_TX(usartOf(m_resources));
    }
    LL_USART_Disable(usartOf(m_resources));

    taskENTER_CRITICAL();
    if (m_sends)
    {
        m_sendQueue.clear();
    }
    m_sendRunSize = 0;
    interruptTargets[indexOf(m_id)] = nullptr;
    taskEXIT_CRITICAL();
}

ring::Pieces UsartPort::takeReceived()
{
    // NDTR counts down from the size of the ring, and takes it again at the end of each lap: read
    // as 0 in between, it is the end of the ring, so its start.
    const std::size_t position =
        (m_receiveRing.size() -
         LL_DMA_GetDataLength(dmaOf(m_resources), m_resources.receiveStream)) %
        m_receiveRing.size();
    // The ring is read after the count: neither the compiler nor the core reads it before.
    __DMB();
    const ring::Pieces pieces = ring::received(m_receiveRing, m_readPosition, position);
    m_readPosition = position;
    if (m_lapWatch.takeLapped())
    {
        taskENTER_CRITICAL();
        ++m_counts.laps;
        taskEXIT_CRITICAL();
    }
    return pieces;
}

UsartPort::SendResult UsartPort::send(std::span<const std::uint8_t> bytes)
{
    if (!m_sends)
    {
        return SendResult::FAILED;
    }
    bool pushed = false;
    taskENTER_CRITICAL();
    if (m_started)
    {
        pushed = m_sendQueue.push(bytes);
        if (pushed && m_sendRunSize == 0)
        {
            startSendRun();
        }
    }
    taskEXIT_CRITICAL();
    return pushed ? SendResult::OK : SendResult::FAILED;
}

UsartPort::SendResult UsartPort::sendInPlace(std::span<const std::uint8_t> head,
                                             std::span<const std::uint8_t> run)
{
    if (!m_sends || run.size() > MAX_RING_SIZE)
    {
        return SendResult::FAILED;
    }
    bool pushed = false;
    taskENTER_CRITICAL();
    if (m_started)
    {
        pushed = m_sendQueue.pushInPlace(head, run);
        if (pushed && m_sendRunSize == 0)
        {
            startSendRun();
        }
    }
    taskEXIT_CRITICAL();
    return pushed ? SendResult::OK : SendResult::FAILED;
}

UartCounters UsartPort::counters() const
{
    taskENTER_CRITICAL();
    const UartCounters counts = m_counts;
    taskEXIT_CRITICAL();
    return counts;
}

void UsartPort::onUsartInterrupt()
{
    constexpr std::uint32_t ERRORS = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    const std::uint32_t status = usartOf(m_resources)->SR;
    if ((status & (ERRORS | USART_SR_IDLE)) == 0U)
    {
        return;
    }
    // SR, read above, then DR clears them (RM0090, 30.6.1). The DMA took the byte of DR as soon as
    // it came: the read takes none from it, but one that would end between the two reads.
    static_cast<void>(LL_USART_ReceiveData8(usartOf(m_resources)));
    if ((status & ERRORS) != 0U)
    {
        const UBaseType_t interruptMask = taskENTER_CRITICAL_FROM_ISR();
        if ((status & USART_SR_ORE) != 0U)
        {
            ++m_counts.overruns;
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
        m_listener->onReceivedFromInterrupt();
    }
}

void UsartPort::onReceiveDmaInterrupt()
{
    clearFlags(dmaOf(m_resources), m_resources.receiveStream, HALF_TRANSFER | TRANSFER_COMPLETE);
    m_lapWatch.onMark();
    m_listener->onReceivedFromInterrupt();
}

void UsartPort::onSendDmaInterrupt()
{
    DMA_TypeDef *dma = dmaOf(m_resources);
    if (!m_sends || !isAnyFlagSet(dma, m_resources.sendStream, TRANSFER_COMPLETE | TRANSFER_ERROR))
    {
        return;
    }
    clearFlags(dma, m_resources.sendStream, TRANSFER_COMPLETE | TRANSFER_ERROR);
    // A run that failed on the bus is dropped as a run sent: the port does not send it again.
    const UBaseType_t interruptMask = taskENTER_CRITICAL_FROM_ISR();
    m_sendQueue.runSent(m_sendRunSize);
    startSendRun();
    taskEXIT_CRITICAL_FROM_ISR(interruptMask);
}

void UsartPort::startSendRun()
{
    const std::span<const std::uint8_t> run = m_sendQueue.run();
    m_sendRunSize = run.size();
    if (run.empty())
    {
        return;
    }
    DMA_TypeDef *dma = dmaOf(m_resources);
    clearFlags(dma, m_resources.sendStream, ALL_FLAGS);
    LL_DMA_SetMemoryAddress(dma, m_resources.sendStream, chip::dmaAddressOf(run.data()));
    LL_DMA_SetDataLength(dma, m_resources.sendStream, run.size());
    // The bytes of the run are in memory before the DMA reads them.
    __DMB();
    LL_DMA_EnableStream(dma, m_resources.sendStream);
}

} // namespace quadrille::uart

// The interrupts, in the vector table of the node: each goes to the port started on its USART.
// NOLINTBEGIN(readability-identifier-naming): the names of CMSIS

/** @brief The interrupt of USART1 */
extern "C" void USART1_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::USART_1,
                              &quadrille::uart::UsartPort::onUsartInterrupt);
}

/** @brief The interrupt of DMA 2 stream 2, which receives for USART1 */
extern "C" void DMA2_Stream2_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::USART_1,
                              &quadrille::uart::UsartPort::onReceiveDmaInterrupt);
}

/** @brief The interrupt of DMA 2 stream 7, which sends for USART1 */
extern "C" void DMA2_Stream7_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::USART_1,
                              &quadrille::uart::UsartPort::onSendDmaInterrupt);
}

/** @brief The interrupt of USART2 */
extern "C" void USART2_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::USART_2,
                              &quadrille::uart::UsartPort::onUsartInterrupt);
}

/** @brief The interrupt of DMA 1 stream 5, which receives for USART2 */
extern "C" void DMA1_Stream5_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::USART_2,
                              &quadrille::uart::UsartPort::onReceiveDmaInterrupt);
}

/** @brief The interrupt of DMA 1 stream 6, which sends for USART2 */
extern "C" void DMA1_Stream6_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::USART_2,
                              &quadrille::uart::UsartPort::onSendDmaInterrupt);
}

/** @brief The interrupt of UART4 */
extern "C" void UART4_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::UART_4,
                              &quadrille::uart::UsartPort::onUsartInterrupt);
}

/** @brief The interrupt of DMA 1 stream 2, which receives for UART4 */
extern "C" void DMA1_Stream2_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::UART_4,
                              &quadrille::uart::UsartPort::onReceiveDmaInterrupt);
}

/** @brief The interrupt of DMA 1 stream 4, which sends for UART4 */
extern "C" void DMA1_Stream4_IRQHandler()
{
    quadrille::uart::dispatch(quadrille::uart::UsartId::UART_4,
                              &quadrille::uart::UsartPort::onSendDmaInterrupt);
}

// NOLINTEND(readability-identifier-naming)
