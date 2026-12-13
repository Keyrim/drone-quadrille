#pragma once

#include "i2c/types/transfer_result.hpp"

namespace quadrille::i2c
{

/** @brief What an I2C bus calls when a transfer ends */
class AbsI2cListener
{
  public:
    /**
     * @brief Called once per transfer started, when it ends
     * @param result How the transfer ended
     * @note Called from an interrupt, never from within AbsI2cBus::start(); it may start the
     *       next transfer. It may come before AbsI2cBus::start() returns to its caller: what it
     *       reads is set before start() is called.
     */
    virtual void onTransferDone(TransferResult result) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsI2cListener() = default;
};

} // namespace quadrille::i2c
