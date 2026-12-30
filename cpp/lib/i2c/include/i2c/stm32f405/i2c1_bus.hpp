#pragma once

#include "i2c/models/fast_mode_timing.hpp"
#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/types/transfer_result.hpp"

#include <act_os/critical_section.hpp>

#include <cstddef>
#include <cstdint>

namespace quadrille::i2c
{

class AbsI2cListener;

/**
 * @brief The I2C bus of the flight controller board: I2C1, SCL on PB8 and SDA on PB9, master in
 *        fast mode, 400 kHz, its reads through the DMA
 *
 * A transfer runs in the interrupts of I2C1. Each step on the bus, the start, the address, a byte
 * written, ends in an event that asks the next: the bytes written go one at a time, with no DMA.
 * A read of 3 bytes or more goes through DMA 1 stream 0, channel 1, with LAST set so that I2C1
 * NACKs the last byte, and its transfer complete asks the STOP. A read of 1 or 2 bytes follows
 * the sequence of RM0090 for it, by interrupts: the DMA does not end them. The end is told from
 * the interrupt that sees it, once its STOP is on the bus, which the interrupt waits for, about
 * 2.5 us; a transfer that does not end OK leaves I2C1 reset, so that nothing of it reaches the
 * next.
 * @note I2C1, DMA 1 stream 0 and their interrupts belong to this class: one object, made at
 *       start-up, never destroyed, used once init() returned OK. Its interrupts have the priority
 *       of the most urgent that may call FreeRTOS. It starts the cycle counter of the DWT and
 *       reads it, but never writes it: others read it too.
 * @note The state of a transfer is shared by start(), abort(), recover() and the interrupts.
 *       start(), abort() and recover() change it in a critical section of its own, which masks
 *       the interrupts up to the priority of FreeRTOS (BASEPRI): it holds off the interrupts of
 *       the bus, the switch of tasks, and any interrupt that may call start(). Nothing is called
 *       out of the class inside it. start() may be called inside another critical section of
 *       act_os, which nests with this one. The interrupts of the bus, all at one priority, never
 *       interrupt one another.
 */
class I2c1Bus final : public AbsI2cBus
{
  public:
    /** @brief Why init() failed */
    enum class InitResult : std::uint8_t
    {
        OK,       ///< The bus is ready for start()
        BAD_CLOCK ///< The clock of APB1 does not allow the fast mode (timing::fastMode())
    };

  public:
    /** @brief Constructor; nothing is touched until init() */
    I2c1Bus() = default;

    /** @brief Never destroyed: lives as long as the program */
    ~I2c1Bus() override = default;

    I2c1Bus(const I2c1Bus &) = delete;
    I2c1Bus(I2c1Bus &&) = delete;
    I2c1Bus &operator=(const I2c1Bus &) = delete;
    I2c1Bus &operator=(I2c1Bus &&) = delete;

  public:
    /**
     * @brief Set up PB8 and PB9, I2C1 at 400 kHz, DMA 1 stream 0, the cycle counter of the DWT and
     *        the interrupts
     * @note Once, before the first start(), from a task or before the scheduler, once the clocks
     *       of the chip are set: reads SystemCoreClock and the prescaler of APB1.
     * @return OK if the bus is ready; BAD_CLOCK when the clock of APB1 does not allow the fast
     *         mode, nothing touched then
     */
    [[nodiscard]] InitResult init();

    /**
     * @brief Start a transfer: its START, and the rest from the interrupts
     * @param transfer A 7-bit address; when write is empty, the read starts at once, and when
     *        both are empty, the address alone is sent; a read of at most 65535 bytes, what DMA 1
     *        moves at once, in a memory that DMA 1 reaches: not the CCM RAM, unused today. The
     *        spans live until the end is told.
     * @param listener Called once when the transfer ends, from an interrupt of the bus
     * @return OK if the transfer runs; BUSY while another one runs, or while abort() or
     *         recover() works on I2C1
     * @note Never waits; from a task, or from an interrupt at the priority of those of the bus or
     *       less urgent, the listener included.
     */
    [[nodiscard]] StartResult start(const I2cTransfer &transfer, AbsI2cListener &listener) override;

    /**
     * @brief End the transfer that runs: its interrupts off first, the DMA off, a STOP, then
     *        I2C1 reset, so that nothing of it reaches the next
     * @note Once it returns, the listener is not called for that transfer. From the task that
     *       owns the bus; starts the cycle counter of the DWT again, in case a debugger stopped
     *       it, then spins on it at most 100 us, for the START and the STOP on the bus. Nothing
     *       more when no transfer runs.
     */
    void abort() override;

    /**
     * @brief Free a bus that a device holds: when SDA reads low or I2C1 reads busy, I2C1 off,
     *        up to 9 pulses on SCL until SDA reads high, a STOP by hand, then I2C1 reset
     * @note From the task that owns the bus, never while a transfer runs: one that runs is ended
     *       first, as abort() does, its listener never called. Starts the cycle counter of the DWT
     *       again, in case a debugger stopped it, then spins on it about 100 us; nothing more
     *       when the bus is free.
     * @return OK if SDA reads high; STUCK if it still reads low
     */
    [[nodiscard]] RecoverResult recover() override;

    /** @brief Handle the event interrupt of I2C1: a start, an address or a byte on the bus */
    void onEventInterrupt();

    /** @brief Handle the error interrupt of I2C1: a NACK, a bus error, a lost arbitration, an
     *         overrun */
    void onErrorInterrupt();

    /** @brief Handle the interrupt of DMA 1 stream 0: the bytes of a read are in memory */
    void onReceiveDmaInterrupt();

  private:
    /** @brief Where the transfer is, from start() to its end */
    enum class Phase : std::uint8_t
    {
        IDLE,          ///< No transfer: start() takes one
        WRITE_START,   ///< The START of the write is asked; waits for SB
        WRITE_ADDRESS, ///< The address of the write is sent; waits for ADDR
        WRITING,       ///< A byte is written; waits for BTF
        READ_START,    ///< The START or the repeated start of the read is asked; waits for SB
        READ_ADDRESS,  ///< The address of the read is sent; waits for ADDR
        READING_ONE,   ///< The one byte is read, its STOP asked; waits for RXNE
        READING_TWO,   ///< The two bytes are read, POS set; waits for BTF
        READING_DMA,   ///< The DMA reads the bytes; waits for its transfer complete
        HELD           ///< abort() or recover() works on I2C1: start() refuses, the interrupts
                       ///< do nothing
    };

  private:
    /** @brief The SB of the START of the write or of the read: send the address */
    void onStartSent();

    /** @brief The ADDR of the write: the first byte, or the STOP when there is none */
    void onWriteAddressSent();

    /** @brief The BTF of a byte written: the next byte, the repeated start of the read, or the
     *         STOP */
    void onByteWritten();

    /** @brief The ADDR of the read: the sequence of RM0090 for its length */
    void onReadAddressSent();

    /** @brief The RXNE of the one byte read: its STOP is already asked */
    void onOneByteRead();

    /** @brief The BTF of the two bytes read: the STOP, then the two bytes */
    void onTwoBytesRead();

    /**
     * @brief End the transfer from an interrupt: its interrupts and the DMA off, its STOP on the
     *        bus, I2C1 reset unless OK, then the listener told
     * @param result How the transfer ended; BUS_ERROR when its STOP is not on the bus in time
     */
    void end(TransferResult result);

    /**
     * @brief Take I2C1 from start() and from the interrupts, for abort() or recover(): the
     *        transfer forgotten, its interrupts off
     * @return The phase it was in: IDLE when no transfer ran
     */
    [[nodiscard]] Phase hold();

    /** @brief Give I2C1 back to start(), after hold() */
    void release();

  private:
    /** @brief The registers of the fast mode, from init(); written again at each reset */
    FastModeTiming m_timing{};

    /** @brief The transfer that runs; guarded as m_phase */
    I2cTransfer m_transfer{};

    /** @brief Called at the end of the transfer that runs; guarded as m_phase */
    AbsI2cListener *m_listener{nullptr};

    /** @brief The bytes of m_transfer.write in DR so far; guarded as m_phase */
    std::size_t m_written{0};

    /** @brief Whether the transfer that runs has asked its STOP, which its end then only waits
     *         for; guarded as m_phase */
    bool m_stopAsked{false};

    /** @brief Where the transfer is: changed by start(), hold() and release() inside m_section,
     *         and by the interrupts of the bus */
    Phase m_phase{Phase::IDLE};

    /** @brief The critical section of start(), hold() and release(); its own, never one given */
    act::os::CriticalSection m_section;
};

} // namespace quadrille::i2c
