#pragma once

#include "i2c/models/i2c_transfer.hpp"

#include <cstdint>

namespace quadrille::i2c
{

class AbsI2cListener;

/** @brief An I2C bus master, which runs one transfer at a time and never waits for it */
class AbsI2cBus
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,  ///< The transfer runs; its end is told to the listener
        BUSY ///< A transfer runs; nothing was started
    };

    /** @brief Why recover() failed */
    enum class RecoverResult : std::uint8_t
    {
        OK,   ///< The bus is free
        STUCK ///< SDA is still low after the recovery
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsI2cBus() = default;

  public:
    /**
     * @brief Start a transfer
     * @param transfer What to write and to read; its spans must live until the end is told
     * @param listener Called once when the transfer ends, never from within start()
     * @return OK if the transfer runs, BUSY while another one runs
     * @note Never waits; from a task or an interrupt.
     * @note The end may come, from an interrupt, before start() returns to its caller: the caller
     *       sets everything the end reads before it calls start().
     */
    [[nodiscard]] virtual StartResult start(const I2cTransfer &transfer,
                                            AbsI2cListener &listener) = 0;

    /**
     * @brief End the transfer that runs
     * @note Once it returns, the listener is not called for that transfer; from a task only.
     */
    virtual void abort() = 0;

    /**
     * @brief Free a bus that a device holds
     * @return OK if the bus is free, STUCK if SDA is still low
     * @note From a task, never while a transfer runs; may spin about 100 us.
     */
    [[nodiscard]] virtual RecoverResult recover() = 0;
};

} // namespace quadrille::i2c
