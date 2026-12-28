#include "esc/stm32f405/tim3_dshot_backend.hpp"

#include "chip/stm32f405/apb_clocks.hpp"
#include "chip/stm32f405/dma_address.hpp"
#include "esc/constants/esc_timings.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"
#include "esc/services/dshot_pacer.hpp"
#include "esc/services/dshot_request.hpp"
#include "esc/utilities/dshot_frame.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_dma.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_tim.h>
#include <task.h>

#include <array>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace quadrille::esc
{

namespace
{

    /** @brief The clock of TIM3 and TIM6, in Hz, at which the ticks of a bit are counted */
    constexpr std::uint32_t TIMER_HZ = 84'000'000U;

    /** @brief The frequency of the counter of TIM6, in Hz: one tick per microsecond */
    constexpr std::uint32_t BEAT_COUNTER_HZ = 1'000'000U;

    /** @brief The ticks of TIM6 between two beats */
    constexpr auto BEAT_TICKS =
        static_cast<std::uint32_t>(std::chrono::microseconds{FRAME_PERIOD}.count());

    /** @brief The stream of DMA 1 that the request of the channel 3 of TIM3 reaches, by the channel
     *         5 of the DMA (RM0090, 10.3.3) */
    constexpr std::uint32_t STREAM = LL_DMA_STREAM_7;

    /** @brief Every flag of the stream */
    constexpr std::uint32_t ALL_FLAGS = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 |
                                        DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;

    /** @brief The channels of TIM3, in the order of the outputs */
    constexpr std::array<std::uint32_t, ESC_OUTPUTS> CHANNELS{
        LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH3, LL_TIM_CHANNEL_CH4};

    /** @brief The backend the two interrupts are given to, once started */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): reached by the interrupts
    Tim3DshotBackend *interruptTarget = nullptr;

    // The addresses of the peripherals, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief TIM3, the timer of the bits */
    TIM_TypeDef *tim3()
    {
        return TIM3;
    }

    /** @brief TIM6, the timer of the beat */
    TIM_TypeDef *tim6()
    {
        return TIM6;
    }

    /** @brief DMA 1, the one of the stream */
    DMA_TypeDef *dma1()
    {
        return DMA1;
    }

    /** @brief The port of the outputs 1 and 2 */
    GPIO_TypeDef *gpioA()
    {
        return GPIOA;
    }

    /** @brief The port of the outputs 3 and 4 */
    GPIO_TypeDef *gpioB()
    {
        return GPIOB;
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /**
     * @brief Set TIM3 up from its reset, and start it: a bit a turn, the four lines low, no request
     * @note From its reset, and not from what it was doing: a frame cut in the middle of a burst
     *       leaves values in its compare registers, and maybe its next write on another output than
     *       the first.
     */
    void resetBitTimer()
    {
        LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_TIM3);
        LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_TIM3);
        LL_TIM_SetAutoReload(tim3(), DSHOT_BIT_TICKS - 1U);
        for (const std::uint32_t channel : CHANNELS)
        {
            LL_TIM_OC_SetMode(tim3(), channel, LL_TIM_OCMODE_PWM1);
            // What the DMA writes during a bit is loaded, for the four lines at once, at the next.
            LL_TIM_OC_EnablePreload(tim3(), channel);
            LL_TIM_CC_EnableChannel(tim3(), channel);
        }
        // The request comes at the end of each turn, not when the counter reaches the compare
        // register: it is 0 between two frames.
        LL_TIM_CC_SetDMAReqTrigger(tim3(), LL_TIM_CCDMAREQUEST_UPDATE);
        LL_TIM_ConfigDMABurst(tim3(),
                              LL_TIM_DMABURST_BASEADDR_CCR1,
                              LL_TIM_DMABURST_LENGTH_4TRANSFERS);
        LL_TIM_EnableCounter(tim3());
    }

    /** @brief Put a pin on TIM3, its line low when the timer does not drive it */
    void setUpPin(GPIO_TypeDef *gpio, std::uint32_t pin)
    {
        LL_GPIO_SetAFPin_0_7(gpio, pin, LL_GPIO_AF_2);
        LL_GPIO_SetPinSpeed(gpio, pin, LL_GPIO_SPEED_FREQ_HIGH);
        LL_GPIO_SetPinOutputType(gpio, pin, LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinPull(gpio, pin, LL_GPIO_PULL_DOWN);
        LL_GPIO_SetPinMode(gpio, pin, LL_GPIO_MODE_ALTERNATE);
    }

    /** @brief Disable the stream, and wait until it is off */
    void disableStream()
    {
        LL_DMA_DisableStream(dma1(), STREAM);
        // The stream ends the transfer in progress first: it may be set up once EN reads 0
        // (RM0090, 10.3.17).
        while (LL_DMA_IsEnabledStream(dma1(), STREAM) != 0U)
        {
        }
    }

    /** @brief Set the stream up, left disabled: half words, from a burst to the register by which
     *         TIM3 takes a burst, once, in direct mode */
    void setUpStream()
    {
        disableStream();
        LL_DMA_SetChannelSelection(dma1(), STREAM, LL_DMA_CHANNEL_5);
        LL_DMA_SetDataTransferDirection(dma1(), STREAM, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
        LL_DMA_SetMode(dma1(), STREAM, LL_DMA_MODE_NORMAL);
        LL_DMA_SetStreamPriorityLevel(dma1(), STREAM, LL_DMA_PRIORITY_VERYHIGH);
        LL_DMA_SetPeriphIncMode(dma1(), STREAM, LL_DMA_PERIPH_NOINCREMENT);
        LL_DMA_SetMemoryIncMode(dma1(), STREAM, LL_DMA_MEMORY_INCREMENT);
        LL_DMA_SetPeriphSize(dma1(), STREAM, LL_DMA_PDATAALIGN_HALFWORD);
        LL_DMA_SetMemorySize(dma1(), STREAM, LL_DMA_MDATAALIGN_HALFWORD);
        LL_DMA_DisableFifoMode(dma1(), STREAM);
        LL_DMA_SetPeriphAddress(dma1(), STREAM, TIM3_BASE + offsetof(TIM_TypeDef, DMAR));
        LL_DMA_EnableIT_TC(dma1(), STREAM);
        LL_DMA_EnableIT_TE(dma1(), STREAM);
    }

    /** @brief Set TIM6 up, left stopped: its interrupt FRAME_PERIOD after its counter was at 0 */
    void setUpBeatTimer()
    {
        LL_TIM_SetPrescaler(tim6(), (TIMER_HZ / BEAT_COUNTER_HZ) - 1U);
        LL_TIM_SetAutoReload(tim6(), BEAT_TICKS - 1U);
        // Only the end of its count raises its flag: not the update generated next, which loads the
        // prescaler now.
        LL_TIM_SetUpdateSource(tim6(), LL_TIM_UPDATESOURCE_COUNTER);
        LL_TIM_GenerateEvent_UPDATE(tim6());
        LL_TIM_EnableIT_UPDATE(tim6());
    }

    /** @brief Enable an interrupt of the backend, at the priority of the most urgent that may call
     *         FreeRTOS */
    void enableInterrupt(IRQn_Type interrupt)
    {
        NVIC_SetPriority(interrupt, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
        NVIC_ClearPendingIRQ(interrupt);
        NVIC_EnableIRQ(interrupt);
    }

} // namespace

AbsEscBackend::StartResult Tim3DshotBackend::start()
{
    if (chip::apbTimerClockHz(chip::ApbBus::APB1) != TIMER_HZ)
    {
        return StartResult::NO_OUTPUT;
    }
    // One backend at once: the interrupts reach one object.
    taskENTER_CRITICAL();
    const bool taken = interruptTarget != nullptr;
    if (!taken)
    {
        interruptTarget = this;
    }
    taskEXIT_CRITICAL();
    if (taken)
    {
        return StartResult::BUSY;
    }

    writeBurst(EscCommands{}, m_stops);

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOA | LL_AHB1_GRP1_PERIPH_GPIOB |
                             LL_AHB1_GRP1_PERIPH_DMA1);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3 | LL_APB1_GRP1_PERIPH_TIM6);
    // The pins on TIM3 only once it holds the lines low.
    resetBitTimer();
    setUpPin(gpioA(), LL_GPIO_PIN_6);
    setUpPin(gpioA(), LL_GPIO_PIN_7);
    setUpPin(gpioB(), LL_GPIO_PIN_0);
    setUpPin(gpioB(), LL_GPIO_PIN_1);
    setUpStream();
    setUpBeatTimer();
    enableInterrupt(DMA1_Stream7_IRQn);
    enableInterrupt(TIM6_DAC_IRQn);

    // The first beat, by hand: it starts the stops, and the time to the next one.
    taskENTER_CRITICAL();
    startFrame(m_pacer.onBeat());
    LL_TIM_EnableCounter(tim6());
    taskEXIT_CRITICAL();
    return StartResult::OK;
}

AbsEscBackend::SendResult Tim3DshotBackend::send(const EscCommands &commands)
{
    taskENTER_CRITICAL();
    const DshotPacer::Frame written = m_pacer.beginWrite();
    taskEXIT_CRITICAL();

    // The interrupts go on with the other frames meanwhile.
    writeBurst(commands, burstOf(written));

    taskENTER_CRITICAL();
    startFrame(m_pacer.commit());
    const std::uint32_t lostFrames = m_pacer.lateFrames() + m_dmaErrors;
    taskEXIT_CRITICAL();

    const bool hasLost = lostFrames != m_lostFrames;
    m_lostFrames = lostFrames;
    return hasLost ? SendResult::FAILED : SendResult::OK;
}

std::uint32_t Tim3DshotBackend::silences() const
{
    taskENTER_CRITICAL();
    const std::uint32_t silences = m_pacer.silences();
    taskEXIT_CRITICAL();
    return silences;
}

void Tim3DshotBackend::request(std::size_t output)
{
    // Out of the critical section, so that a wrong output stops the program with the interrupts on:
    // they go on, and the hold sends the stops.
    assert(output < ESC_OUTPUTS);
    taskENTER_CRITICAL();
    m_request.ask(output);
    taskEXIT_CRITICAL();
}

std::uint32_t Tim3DshotBackend::lateFrames() const
{
    taskENTER_CRITICAL();
    const std::uint32_t lateFrames = m_pacer.lateFrames();
    taskEXIT_CRITICAL();
    return lateFrames;
}

std::uint32_t Tim3DshotBackend::dmaErrors() const
{
    taskENTER_CRITICAL();
    const std::uint32_t dmaErrors = m_dmaErrors;
    taskEXIT_CRITICAL();
    return dmaErrors;
}

void Tim3DshotBackend::onDmaInterrupt()
{
    const std::uint32_t flags = dma1()->HISR & (DMA_HISR_TCIF7 | DMA_HISR_TEIF7);
    if (flags == 0U)
    {
        // The end of a frame that is gone: another start took its flags.
        return;
    }
    dma1()->HIFCR = ALL_FLAGS;
    LL_TIM_DisableDMAReq_CC3(tim3());
    if ((flags & DMA_HISR_TEIF7) != 0U)
    {
        // The stream turned itself off in the middle of the frame, whose last bit the timer would
        // send again and again. The frame is over: the next one leaves as after any other.
        ++m_dmaErrors;
        resetBitTimer();
    }
    // Before the pacer, which may make another burst the current one.
    m_request.onOver();
    startFrame(m_pacer.onFrameEnd());
}

void Tim3DshotBackend::onBeatInterrupt()
{
    if (LL_TIM_IsActiveFlag_UPDATE(tim6()) == 0U)
    {
        // A beat that is gone: another start took its flag.
        return;
    }
    LL_TIM_ClearFlag_UPDATE(tim6());
    // A late frame that asked is cut by the start that follows.
    m_request.onOver();
    startFrame(m_pacer.onBeat());
}

DshotBurst &Tim3DshotBackend::burstOf(DshotPacer::Frame frame)
{
    switch (frame)
    {
        case DshotPacer::Frame::FIRST:
            return m_first;
        case DshotPacer::Frame::SECOND:
            return m_second;
        case DshotPacer::Frame::NONE:
        case DshotPacer::Frame::STOPS:
            break;
    }
    return m_stops;
}

void Tim3DshotBackend::startFrame(DshotPacer::Frame frame)
{
    if (frame == DshotPacer::Frame::NONE)
    {
        return;
    }

    LL_TIM_DisableDMAReq_CC3(tim3());
    if (LL_DMA_IsEnabledStream(dma1(), STREAM) != 0U)
    {
        // A late frame still runs: it is cut.
        disableStream();
        resetBitTimer();
    }
    // After the stream is off, which sets its end flag: no end of the frame before reaches the
    // pacer from here, and a flag left set would hold the start.
    dma1()->HIFCR = ALL_FLAGS;
    NVIC_ClearPendingIRQ(DMA1_Stream7_IRQn);

    DshotBurst &burst = burstOf(frame);
    // With the stream off, so that the DMA reads no burst while it changes; and before the reset of
    // TIM3 below, whose turn is for the start of the stream only.
    m_request.onStart(burst);
    LL_DMA_SetMemoryAddress(dma1(), STREAM, chip::dmaAddressOf(burst.data()));
    LL_DMA_SetDataLength(dma1(), STREAM, burst.size());
    // A whole turn of TIM3 from here to its next request: no write of the four registers runs
    // across the end of a turn, which would load some of them a bit before the others.
    LL_TIM_SetCounter(tim3(), 0U);
    // The burst is in memory before the DMA reads it.
    __DMB();
    LL_DMA_EnableStream(dma1(), STREAM);
    LL_TIM_EnableDMAReq_CC3(tim3());

    // The next beat is counted from this start: one that waits already is dropped.
    LL_TIM_SetCounter(tim6(), 0U);
    LL_TIM_ClearFlag_UPDATE(tim6());
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
}

} // namespace quadrille::esc

// The interrupts, in the vector table of the node: each goes to the backend started.
// NOLINTBEGIN(readability-identifier-naming): the names of CMSIS

/** @brief The interrupt of DMA 1 stream 7, which sends the frames */
extern "C" void DMA1_Stream7_IRQHandler()
{
    if (quadrille::esc::interruptTarget != nullptr)
    {
        quadrille::esc::interruptTarget->onDmaInterrupt();
    }
}

/** @brief The interrupt of TIM6, the beat of the frames */
extern "C" void TIM6_DAC_IRQHandler()
{
    if (quadrille::esc::interruptTarget != nullptr)
    {
        quadrille::esc::interruptTarget->onBeatInterrupt();
    }
}

// NOLINTEND(readability-identifier-naming)
