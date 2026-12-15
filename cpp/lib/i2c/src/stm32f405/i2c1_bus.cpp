#include "i2c/stm32f405/i2c1_bus.hpp"

#include "i2c/models/fast_mode_timing.hpp"
#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"
#include "i2c/utilities/fast_mode.hpp"

#include <FreeRTOSConfig.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_dma.h>
#include <stm32f4xx_ll_gpio.h>
#include <stm32f4xx_ll_i2c.h>

#include <array>
#include <cstdint>
#include <span>

namespace quadrille::i2c
{

namespace
{

    /** @brief The value of PPRE1 from which APB1 is divided: 0b100, divided by 2 */
    constexpr std::uint32_t PPRE1_FIRST_DIVIDER = 4U;

    /** @brief SCL of I2C1, on GPIOB */
    constexpr std::uint32_t SCL_PIN = LL_GPIO_PIN_8;

    /** @brief SDA of I2C1, on GPIOB */
    constexpr std::uint32_t SDA_PIN = LL_GPIO_PIN_9;

    /** @brief The pins of I2C1 on GPIOB */
    constexpr std::array<std::uint32_t, 2> PINS{SCL_PIN, SDA_PIN};

    /** @brief The interrupts of the bus */
    constexpr std::array<IRQn_Type, 3> INTERRUPTS{I2C1_EV_IRQn, I2C1_ER_IRQn, DMA1_Stream0_IRQn};

    /** @brief The stream of DMA 1 that reads, on its channel 1, I2C1_RX. Stream 0 rather than 5:
     *         5 is the only stream of USART2_RX, wired to the telemetry of the ESC */
    constexpr std::uint32_t RECEIVE_STREAM = LL_DMA_STREAM_0;

    /** @brief The bit of the address byte that asks a read */
    constexpr std::uint32_t READ_BIT = 1U;

    /** @brief The events that raise the event interrupt without ITBUFEN; STOPF and ADD10, of a
     *         slave and of a 10-bit address, never come in a transfer of this bus */
    constexpr std::uint32_t EVENTS =
        I2C_SR1_SB | I2C_SR1_ADDR | I2C_SR1_ADD10 | I2C_SR1_STOPF | I2C_SR1_BTF;

    /** @brief The errors that raise the error interrupt */
    constexpr std::uint32_t ERRORS = I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR |
                                     I2C_SR1_PECERR | I2C_SR1_TIMEOUT | I2C_SR1_SMBALERT;

    /** @brief The interrupts of a transfer, in CR2 */
    constexpr std::uint32_t TRANSFER_INTERRUPTS =
        I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN;

    /** @brief The microseconds in a second */
    constexpr std::uint32_t MICROSECONDS_PER_SECOND = 1'000'000U;

    /** @brief The longest wait of a START or of a STOP asked, in microseconds: a byte and its STOP
     *         take 25 us at 400 kHz */
    constexpr std::uint32_t STOP_TIMEOUT_US = 50U;

    /** @brief Half a pulse on SCL while the bus is freed by hand, in microseconds: 100 kHz, which
     *         every device takes */
    constexpr std::uint32_t HALF_PULSE_US = 5U;

    /** @brief The most pulses on SCL to free SDA: a byte and its acknowledge, which a device may
     *         still be sending */
    constexpr unsigned int MAX_PULSES = 9U;

    /** @brief The bus the interrupts of I2C1 and of its stream are given to, once set up */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): reached by the interrupts
    I2c1Bus *interruptTarget = nullptr;

    // The addresses of the peripherals and of the core, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief I2C1, the peripheral of the bus */
    I2C_TypeDef *i2c1()
    {
        return I2C1;
    }

    /** @brief DMA 1, whose stream 0 reads for I2C1 */
    DMA_TypeDef *dma1()
    {
        return DMA1;
    }

    /** @brief GPIOB, the port of the pins of I2C1 */
    GPIO_TypeDef *gpiob()
    {
        return GPIOB;
    }

    /** @brief Get the count of the cycle counter of the DWT */
    std::uint32_t cycleCount()
    {
        return DWT->CYCCNT;
    }

    /** @brief Start the cycle counter of the DWT, which the waits of the bus read */
    void startCycleCounter()
    {
        DCB->DEMCR = DCB->DEMCR | DCB_DEMCR_TRCENA_Msk;
        DWT->CTRL = DWT->CTRL | DWT_CTRL_CYCCNTENA_Msk;
    }

    /** @brief Get the frequency of APB1, the clock of I2C1, from the clocks of the chip */
    std::uint32_t apb1ClockHz()
    {
        const std::uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
        if (ppre1 < PPRE1_FIRST_DIVIDER)
        {
            return SystemCoreClock;
        }
        // AHB, at SystemCoreClock, divided by 2^(ppre1 - 3) (RM0090, 7.3.3).
        return SystemCoreClock >> (ppre1 - PPRE1_FIRST_DIVIDER + 1U);
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /**
     * @brief Mask the interrupts up to the priority of FreeRTOS, as its critical sections do, from
     *        a task or from an interrupt
     * @return The mask before, which unmaskInterrupts() puts back
     */
    std::uint32_t maskInterrupts()
    {
        const std::uint32_t mask = __get_BASEPRI();
        __set_BASEPRI_MAX(configMAX_SYSCALL_INTERRUPT_PRIORITY);
        // Masked from the next instruction, as FreeRTOS does.
        __ISB();
        __DSB();
        return mask;
    }

    /** @brief Put back the mask that maskInterrupts() returned */
    void unmaskInterrupts(std::uint32_t mask)
    {
        __set_BASEPRI(mask);
    }

    /** @brief Get the cycles of the core in microseconds */
    std::uint32_t cyclesOf(std::uint32_t microseconds)
    {
        return (SystemCoreClock / MICROSECONDS_PER_SECOND) * microseconds;
    }

    /** @brief Spin for some microseconds, on the cycle counter */
    void spin(std::uint32_t microseconds)
    {
        const std::uint32_t start = cycleCount();
        const std::uint32_t cycles = cyclesOf(microseconds);
        while (cycleCount() - start < cycles)
        {
        }
    }

    /**
     * @brief Spin until a condition holds, for some microseconds at most, on the cycle counter
     * @param condition What is waited for
     * @param microseconds The longest wait
     * @return true once the condition holds; false if it still does not after the wait
     */
    template <typename Condition>
    bool spinUntil(Condition condition, std::uint32_t microseconds)
    {
        const std::uint32_t start = cycleCount();
        const std::uint32_t cycles = cyclesOf(microseconds);
        for (;;)
        {
            // The time read before the condition: a wait interrupted past its end reads it once
            // more.
            const bool over = cycleCount() - start >= cycles;
            if (condition())
            {
                return true;
            }
            if (over)
            {
                return false;
            }
        }
    }

    /** @brief Get the address of bytes, as the registers of the DMA take it */
    std::uint32_t addressOf(const std::uint8_t *bytes)
    {
        // An address is 32 bits on the STM32.
        // NOLINTNEXTLINE(*-pro-type-reinterpret-cast): the DMA takes an address as a number
        return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(bytes));
    }

    /** @brief Disable the receive stream, and wait until it is off */
    void disableReceiveStream()
    {
        LL_DMA_DisableStream(dma1(), RECEIVE_STREAM);
        // The stream ends the transfer in progress first: it may be set up once EN reads 0
        // (RM0090, 10.3.17).
        while (LL_DMA_IsEnabledStream(dma1(), RECEIVE_STREAM) != 0U)
        {
        }
    }

    /** @brief Clear every flag of the receive stream; set, they would hold its next start */
    void clearReceiveStreamFlags()
    {
        LL_DMA_ClearFlag_HT0(dma1());
        LL_DMA_ClearFlag_TC0(dma1());
        LL_DMA_ClearFlag_TE0(dma1());
        LL_DMA_ClearFlag_DME0(dma1());
        LL_DMA_ClearFlag_FE0(dma1());
    }

    /** @brief Set the receive stream up, left disabled: channel 1, one byte at a time, from DR of
     *         I2C1 to the memory, in direct mode, its transfer complete and error interrupts on */
    void setUpReceiveStream()
    {
        disableReceiveStream();
        LL_DMA_SetChannelSelection(dma1(), RECEIVE_STREAM, LL_DMA_CHANNEL_1);
        LL_DMA_SetDataTransferDirection(dma1(), RECEIVE_STREAM, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
        LL_DMA_SetMode(dma1(), RECEIVE_STREAM, LL_DMA_MODE_NORMAL);
        LL_DMA_SetStreamPriorityLevel(dma1(), RECEIVE_STREAM, LL_DMA_PRIORITY_HIGH);
        LL_DMA_SetPeriphIncMode(dma1(), RECEIVE_STREAM, LL_DMA_PERIPH_NOINCREMENT);
        LL_DMA_SetMemoryIncMode(dma1(), RECEIVE_STREAM, LL_DMA_MEMORY_INCREMENT);
        LL_DMA_SetPeriphSize(dma1(), RECEIVE_STREAM, LL_DMA_PDATAALIGN_BYTE);
        LL_DMA_SetMemorySize(dma1(), RECEIVE_STREAM, LL_DMA_MDATAALIGN_BYTE);
        LL_DMA_DisableFifoMode(dma1(), RECEIVE_STREAM);
        LL_DMA_SetPeriphAddress(dma1(), RECEIVE_STREAM, LL_I2C_DMA_GetRegAddr(i2c1()));
        clearReceiveStreamFlags();
        LL_DMA_EnableIT_TC(dma1(), RECEIVE_STREAM);
        LL_DMA_EnableIT_TE(dma1(), RECEIVE_STREAM);
    }

    /** @brief Start the receive stream on the bytes of a read */
    void startReceiveStream(std::span<std::uint8_t> bytes)
    {
        clearReceiveStreamFlags();
        LL_DMA_SetMemoryAddress(dma1(), RECEIVE_STREAM, addressOf(bytes.data()));
        LL_DMA_SetDataLength(dma1(), RECEIVE_STREAM, bytes.size());
        LL_DMA_EnableStream(dma1(), RECEIVE_STREAM);
    }

    /** @brief Stop the receive stream, its flags cleared */
    void stopReceiveStream()
    {
        disableReceiveStream();
        clearReceiveStreamFlags();
    }

    /** @brief Put PB8 and PB9 on I2C1: alternate function 4, open drain, no pull, the board pulls
     *         them up */
    void setUpPins()
    {
        for (const std::uint32_t pin : PINS)
        {
            LL_GPIO_SetAFPin_8_15(gpiob(), pin, LL_GPIO_AF_4);
            LL_GPIO_SetPinSpeed(gpiob(), pin, LL_GPIO_SPEED_FREQ_HIGH);
            LL_GPIO_SetPinOutputType(gpiob(), pin, LL_GPIO_OUTPUT_OPENDRAIN);
            LL_GPIO_SetPinPull(gpiob(), pin, LL_GPIO_PULL_NO);
            LL_GPIO_SetPinMode(gpiob(), pin, LL_GPIO_MODE_ALTERNATE);
        }
    }

    /** @brief Give PB8 and PB9 to I2C1 (LL_GPIO_MODE_ALTERNATE) or to the code
     *         (LL_GPIO_MODE_OUTPUT), open drain both */
    void setPinsMode(std::uint32_t mode)
    {
        for (const std::uint32_t pin : PINS)
        {
            LL_GPIO_SetPinMode(gpiob(), pin, mode);
        }
    }

    /** @brief Whether SDA reads high, whoever drives the pin */
    bool sdaIsHigh()
    {
        return LL_GPIO_IsInputPinSet(gpiob(), SDA_PIN) != 0U;
    }

    /** @brief Whether a START asked is not on the bus yet */
    bool startPending()
    {
        return (i2c1()->CR1 & I2C_CR1_START) != 0U;
    }

    /** @brief Whether a STOP asked is not on the bus yet */
    bool stopPending()
    {
        return (i2c1()->CR1 & I2C_CR1_STOP) != 0U;
    }

    /**
     * @brief Clear the error flags of I2C1 that are set
     * @return The errors that were set
     */
    std::uint32_t clearErrors()
    {
        const std::uint32_t errors = i2c1()->SR1 & ERRORS;
        // An error flag is cleared by a 0 written, and left by a 1; the other bits of SR1 are read
        // only (RM0090, 27.6.6).
        i2c1()->SR1 = ERRORS & ~errors;
        return errors;
    }

    /**
     * @brief Reset I2C1, and set it up again: a master at 400 kHz, enabled, its interrupts and its
     *        DMA off
     * @param timing The registers of the fast mode
     * @note SWRST clears every register and every flag: the flags of a transfer that failed, a
     *       BUSY left by a glitch (errata of the STM32F40x, I2C).
     */
    void setUpI2c(const FastModeTiming &timing)
    {
        LL_I2C_EnableReset(i2c1());
        LL_I2C_DisableReset(i2c1());
        // Bit 14 of OAR1 kept at 1, as RM0090 asks (27.6.3); the own address of a master is unused.
        LL_I2C_SetOwnAddress1(i2c1(), 0U, LL_I2C_OWNADDRESS1_7BIT);
        // CR2 out of the reset: its clock only, no interrupt, no DMA.
        i2c1()->CR2 = timing.freq;
        LL_I2C_SetClockSpeedMode(i2c1(), LL_I2C_CLOCK_SPEED_FAST_MODE);
        LL_I2C_SetDutyCycle(i2c1(), LL_I2C_DUTYCYCLE_2);
        LL_I2C_SetClockPeriod(i2c1(), timing.ccr);
        LL_I2C_SetRiseTime(i2c1(), timing.trise);
        LL_I2C_Enable(i2c1());
    }

    /**
     * @brief Put a STOP on the bus, unless the transfer asked it already or I2C1 is not its
     *        master, and wait until it is there
     * @param stopAsked Whether the transfer asked its STOP: it is then only waited for. Told from
     *        MSL and STOP read one after the other, a STOP asked that ends between both reads
     *        would be asked again, I2C1 no longer master: that second one never comes.
     * @return true once no START nor STOP is pending; false if one still is after STOP_TIMEOUT_US,
     *         the bus held
     */
    bool stopTheBus(bool stopAsked)
    {
        // No write of CR1 while a START or a STOP is pending: it could ask a second one
        // (RM0090, 27.6.1).
        if (!spinUntil([] { return !startPending(); }, STOP_TIMEOUT_US))
        {
            return false;
        }
        if (!stopAsked && LL_I2C_IsActiveFlag_MSL(i2c1()) != 0U)
        {
            // A byte being read is NACKed, so that the device lets SDA go for the STOP.
            LL_I2C_AcknowledgeNextData(i2c1(), LL_I2C_NACK);
            LL_I2C_GenerateStopCondition(i2c1());
        }
        // ADDR, BTF and RXNE hold SCL low: cleared by reads of SR1, SR2 and DR, the byte in
        // progress ends and the STOP follows.
        LL_I2C_ClearFlag_ADDR(i2c1());
        static_cast<void>(LL_I2C_ReceiveData8(i2c1()));
        return spinUntil([] { return !stopPending(); }, STOP_TIMEOUT_US);
    }

    /**
     * @brief Turn the interrupts and the DMA of a transfer off, and put its STOP on the bus
     * @param stopAsked Whether the transfer asked its STOP, as stopTheBus()
     * @return true once the STOP is on the bus, as stopTheBus()
     */
    bool endOnTheBus(bool stopAsked)
    {
        i2c1()->CR2 = i2c1()->CR2 & ~(TRANSFER_INTERRUPTS | I2C_CR2_DMAEN | I2C_CR2_LAST);
        stopReceiveStream();
        return stopTheBus(stopAsked);
    }

    /**
     * @brief End a transfer that runs, from a task, its interrupts off: a STOP, then I2C1 reset
     * @param timing The registers of the fast mode
     * @param stopAsked Whether the transfer asked its STOP, as stopTheBus()
     * @note A STOP not on the bus in time is left to I2c1Bus::recover(): SDA or SCL then held low,
     *       I2C1 reads busy.
     */
    void abandonTransfer(const FastModeTiming &timing, bool stopAsked)
    {
        static_cast<void>(endOnTheBus(stopAsked));
        setUpI2c(timing);
    }

    /** @brief Whether no device holds the bus: SDA high, and I2C1 not busy */
    bool busIsFree()
    {
        return sdaIsHigh() && LL_I2C_IsActiveFlag_BUSY(i2c1()) == 0U;
    }

    /** @brief Pulse SCL by hand, up to MAX_PULSES times, until SDA reads high: the device that
     *         holds SDA ends the byte it sends */
    void pulseScl()
    {
        for (unsigned int pulse = 0U; pulse < MAX_PULSES && !sdaIsHigh(); ++pulse)
        {
            LL_GPIO_ResetOutputPin(gpiob(), SCL_PIN);
            spin(HALF_PULSE_US);
            LL_GPIO_SetOutputPin(gpiob(), SCL_PIN);
            spin(HALF_PULSE_US);
        }
    }

    /** @brief A STOP by hand, SCL high: SDA low, a pulse on SCL, SDA high. Every device drops the
     *         transfer it saw; both lines toggled, I2C1 no longer reads busy once reset (errata of
     *         the STM32F40x, I2C) */
    void stopByHand()
    {
        LL_GPIO_ResetOutputPin(gpiob(), SDA_PIN);
        spin(HALF_PULSE_US);
        LL_GPIO_ResetOutputPin(gpiob(), SCL_PIN);
        spin(HALF_PULSE_US);
        LL_GPIO_SetOutputPin(gpiob(), SCL_PIN);
        spin(HALF_PULSE_US);
        LL_GPIO_SetOutputPin(gpiob(), SDA_PIN);
        spin(HALF_PULSE_US);
    }

    /**
     * @brief Free a bus a device holds: I2C1 off, the pins taken as outputs, SCL pulsed until SDA
     *        reads high, a STOP by hand, then the pins given back and I2C1 reset
     * @param timing The registers of the fast mode
     * @return OK if SDA reads high after the STOP; STUCK if it still reads low
     */
    AbsI2cBus::RecoverResult freeBus(const FastModeTiming &timing)
    {
        LL_I2C_Disable(i2c1());
        // Released high before they are outputs, so that taking them pulls neither low.
        LL_GPIO_SetOutputPin(gpiob(), SCL_PIN | SDA_PIN);
        setPinsMode(LL_GPIO_MODE_OUTPUT);
        pulseScl();
        stopByHand();
        const bool freed = sdaIsHigh();
        setPinsMode(LL_GPIO_MODE_ALTERNATE);
        setUpI2c(timing);
        return freed ? AbsI2cBus::RecoverResult::OK : AbsI2cBus::RecoverResult::STUCK;
    }

} // namespace

I2c1Bus::InitResult I2c1Bus::init()
{
    const FastModeTiming fast = timing::fastMode(apb1ClockHz());
    if (fast.result != FastModeTiming::Result::OK)
    {
        return InitResult::BAD_CLOCK;
    }
    m_timing = fast;

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPIOB | LL_AHB1_GRP1_PERIPH_DMA1);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C1);
    startCycleCounter();
    setUpPins();
    setUpReceiveStream();
    setUpI2c(m_timing);

    interruptTarget = this;
    for (const IRQn_Type interrupt : INTERRUPTS)
    {
        NVIC_SetPriority(interrupt, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
        NVIC_ClearPendingIRQ(interrupt);
        NVIC_EnableIRQ(interrupt);
    }
    return InitResult::OK;
}

AbsI2cBus::StartResult I2c1Bus::start(const I2cTransfer &transfer, AbsI2cListener &listener)
{
    const std::uint32_t mask = maskInterrupts();
    if (m_phase != Phase::IDLE)
    {
        unmaskInterrupts(mask);
        return StartResult::BUSY;
    }
    m_transfer = transfer;
    m_listener = &listener;
    m_written = 0;
    m_stopAsked = false;
    // With nothing to write, the read starts at once.
    m_phase =
        transfer.write.empty() && !transfer.read.empty() ? Phase::READ_START : Phase::WRITE_START;
    // A read of 2 bytes leaves POS set. CR1 may be written: the STOP before is on the bus.
    LL_I2C_DisableBitPOS(i2c1());
    // An error left in SR1 since the last transfer, as a bus error during its STOP or a glitch on
    // the idle bus, would raise the error interrupt at ITERREN, and fail this transfer.
    static_cast<void>(clearErrors());
    i2c1()->CR2 = i2c1()->CR2 | I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
    LL_I2C_GenerateStartCondition(i2c1());
    unmaskInterrupts(mask);
    return StartResult::OK;
}

void I2c1Bus::abort()
{
    // Started again before the timed spins: a debugger that stopped the counter would stall them.
    startCycleCounter();
    if (hold() != Phase::IDLE)
    {
        abandonTransfer(m_timing, m_stopAsked);
    }
    release();
}

AbsI2cBus::RecoverResult I2c1Bus::recover()
{
    // Started again before the timed spins: a debugger that stopped the counter would stall them.
    startCycleCounter();
    if (hold() != Phase::IDLE)
    {
        abandonTransfer(m_timing, m_stopAsked);
    }
    const RecoverResult result = busIsFree() ? RecoverResult::OK : freeBus(m_timing);
    release();
    return result;
}

void I2c1Bus::onEventInterrupt()
{
    const std::uint32_t status = i2c1()->SR1;
    switch (m_phase)
    {
        case Phase::WRITE_START:
        case Phase::READ_START:
            if ((status & I2C_SR1_SB) != 0U)
            {
                onStartSent();
                return;
            }
            break;
        case Phase::WRITE_ADDRESS:
            if ((status & I2C_SR1_ADDR) != 0U)
            {
                onWriteAddressSent();
                return;
            }
            break;
        case Phase::WRITING:
            if ((status & I2C_SR1_BTF) != 0U)
            {
                onByteWritten();
                return;
            }
            break;
        case Phase::READ_ADDRESS:
            if ((status & I2C_SR1_ADDR) != 0U)
            {
                onReadAddressSent();
                return;
            }
            break;
        case Phase::READING_ONE:
            if ((status & I2C_SR1_RXNE) != 0U)
            {
                onOneByteRead();
                return;
            }
            break;
        case Phase::READING_TWO:
            if ((status & I2C_SR1_BTF) != 0U)
            {
                onTwoBytesRead();
                return;
            }
            break;
        case Phase::IDLE:
        case Phase::READING_DMA:
        case Phase::HELD:
            // No event awaited: the interrupt was left pending by one already handled.
            return;
    }
    // Another event than the one awaited: the bus is not where the transfer is.
    if ((status & EVENTS) != 0U)
    {
        end(TransferResult::BUS_ERROR);
    }
}

void I2c1Bus::onErrorInterrupt()
{
    const std::uint32_t errors = clearErrors();
    if (errors == 0U || m_phase == Phase::IDLE || m_phase == Phase::HELD)
    {
        return;
    }
    // AF alone: the device refused its address or a byte. Any other: the bus failed.
    end((errors & ~I2C_SR1_AF) == 0U ? TransferResult::NACK : TransferResult::BUS_ERROR);
}

void I2c1Bus::onReceiveDmaInterrupt()
{
    const bool complete = LL_DMA_IsActiveFlag_TC0(dma1()) != 0U;
    const bool failed = LL_DMA_IsActiveFlag_TE0(dma1()) != 0U;
    clearReceiveStreamFlags();
    if (m_phase != Phase::READING_DMA || (!complete && !failed))
    {
        return;
    }
    if (failed)
    {
        end(TransferResult::BUS_ERROR);
        return;
    }
    // LAST made I2C1 NACK the last byte; the STOP is asked at the transfer complete of the DMA
    // (RM0090, 27.3.7).
    LL_I2C_GenerateStopCondition(i2c1());
    m_stopAsked = true;
    end(TransferResult::OK);
}

void I2c1Bus::onStartSent()
{
    const bool reading = m_phase == Phase::READ_START;
    // SR1 read, then DR written, clears SB.
    const std::uint32_t address =
        (std::uint32_t{m_transfer.address} << 1U) | (reading ? READ_BIT : 0U);
    LL_I2C_TransmitData8(i2c1(), static_cast<std::uint8_t>(address));
    m_phase = reading ? Phase::READ_ADDRESS : Phase::WRITE_ADDRESS;
}

void I2c1Bus::onWriteAddressSent()
{
    if (m_transfer.write.empty())
    {
        // The address alone, with nothing to read either: the STOP, then ADDR cleared.
        LL_I2C_GenerateStopCondition(i2c1());
        m_stopAsked = true;
        LL_I2C_ClearFlag_ADDR(i2c1());
        end(TransferResult::OK);
        return;
    }
    LL_I2C_ClearFlag_ADDR(i2c1());
    // DR is empty once ADDR is cleared: the first byte goes at once, each next one at the BTF of
    // the one before.
    LL_I2C_TransmitData8(i2c1(), m_transfer.write.front());
    m_written = 1U;
    m_phase = Phase::WRITING;
}

void I2c1Bus::onByteWritten()
{
    if (m_written < m_transfer.write.size())
    {
        // SR1 read, then DR written, clears BTF.
        LL_I2C_TransmitData8(i2c1(), m_transfer.write[m_written]);
        ++m_written;
        return;
    }
    if (m_transfer.read.empty())
    {
        LL_I2C_GenerateStopCondition(i2c1());
        m_stopAsked = true;
        end(TransferResult::OK);
        return;
    }
    // SR1 read, then DR read, clears BTF, which would raise the interrupt again until the
    // repeated start is on the bus.
    static_cast<void>(LL_I2C_ReceiveData8(i2c1()));
    LL_I2C_GenerateStartCondition(i2c1());
    m_phase = Phase::READ_START;
}

void I2c1Bus::onReadAddressSent()
{
    const std::span<std::uint8_t> read = m_transfer.read;
    if (read.size() == 1U)
    {
        // The NACK set before ADDR is cleared; ADDR cleared and the STOP asked with no interrupt
        // in between, before the byte ends (RM0090, 27.3.3; errata of the STM32F40x, I2C, EV6_3).
        LL_I2C_AcknowledgeNextData(i2c1(), LL_I2C_NACK);
        const std::uint32_t primask = __get_PRIMASK();
        __disable_irq();
        LL_I2C_ClearFlag_ADDR(i2c1());
        LL_I2C_GenerateStopCondition(i2c1());
        __set_PRIMASK(primask);
        m_stopAsked = true;
        LL_I2C_EnableIT_BUF(i2c1());
        m_phase = Phase::READING_ONE;
        return;
    }
    if (read.size() == 2U)
    {
        // The NACK and POS set before ADDR is cleared: the first byte ACKed, the second NACKed,
        // and SCL held low at BTF, once both are in (RM0090, 27.3.3).
        LL_I2C_AcknowledgeNextData(i2c1(), LL_I2C_NACK);
        LL_I2C_EnableBitPOS(i2c1());
        LL_I2C_ClearFlag_ADDR(i2c1());
        m_phase = Phase::READING_TWO;
        return;
    }
    // The DMA reads the bytes, ACKed but the last, which LAST NACKs (RM0090, 27.3.7). No event
    // until the end, which the DMA tells.
    startReceiveStream(read);
    LL_I2C_AcknowledgeNextData(i2c1(), LL_I2C_ACK);
    i2c1()->CR2 = (i2c1()->CR2 & ~I2C_CR2_ITEVTEN) | I2C_CR2_DMAEN | I2C_CR2_LAST;
    LL_I2C_ClearFlag_ADDR(i2c1());
    m_phase = Phase::READING_DMA;
}

void I2c1Bus::onOneByteRead()
{
    m_transfer.read.front() = LL_I2C_ReceiveData8(i2c1());
    end(TransferResult::OK);
}

void I2c1Bus::onTwoBytesRead()
{
    // The first byte in DR, the second in the shift register, SCL held low: the STOP before the
    // reads, which let the bus go (RM0090, 27.3.3).
    LL_I2C_GenerateStopCondition(i2c1());
    m_stopAsked = true;
    m_transfer.read[0] = LL_I2C_ReceiveData8(i2c1());
    m_transfer.read[1] = LL_I2C_ReceiveData8(i2c1());
    end(TransferResult::OK);
}

void I2c1Bus::end(TransferResult result)
{
    const TransferResult told = endOnTheBus(m_stopAsked) ? result : TransferResult::BUS_ERROR;
    if (told != TransferResult::OK)
    {
        setUpI2c(m_timing);
    }
    // Forgotten before the listener is told, which may start the next transfer.
    AbsI2cListener *const listener = m_listener;
    m_listener = nullptr;
    m_phase = Phase::IDLE;
    if (listener != nullptr)
    {
        listener->onTransferDone(told);
    }
}

I2c1Bus::Phase I2c1Bus::hold()
{
    const std::uint32_t mask = maskInterrupts();
    const Phase phase = m_phase;
    m_phase = Phase::HELD;
    m_listener = nullptr;
    // The interrupts of the transfer off: a handler that still runs finds HELD, and does nothing.
    i2c1()->CR2 = i2c1()->CR2 & ~TRANSFER_INTERRUPTS;
    unmaskInterrupts(mask);
    return phase;
}

void I2c1Bus::release()
{
    const std::uint32_t mask = maskInterrupts();
    m_phase = Phase::IDLE;
    unmaskInterrupts(mask);
}

} // namespace quadrille::i2c

// The interrupts, in the vector table of the node.
// NOLINTBEGIN(readability-identifier-naming): the names of CMSIS

/** @brief The event interrupt of I2C1 */
extern "C" void I2C1_EV_IRQHandler()
{
    if (quadrille::i2c::interruptTarget != nullptr)
    {
        quadrille::i2c::interruptTarget->onEventInterrupt();
    }
}

/** @brief The error interrupt of I2C1 */
extern "C" void I2C1_ER_IRQHandler()
{
    if (quadrille::i2c::interruptTarget != nullptr)
    {
        quadrille::i2c::interruptTarget->onErrorInterrupt();
    }
}

/** @brief The interrupt of DMA 1 stream 0, which reads for I2C1 */
extern "C" void DMA1_Stream0_IRQHandler()
{
    if (quadrille::i2c::interruptTarget != nullptr)
    {
        quadrille::i2c::interruptTarget->onReceiveDmaInterrupt();
    }
}

// NOLINTEND(readability-identifier-naming)
