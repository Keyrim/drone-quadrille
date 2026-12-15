#pragma once

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace quadrille::baro
{

/** @brief A register written on a chip: the chip, the register and the value */
struct RegisterWrite
{
    std::uint8_t address;
    std::uint8_t reg;
    std::uint8_t value;

    bool operator==(const RegisterWrite &) const = default;
};

/**
 * @brief An I2C bus for the tests, with one BMP581 on it
 * @note A transfer is held until completeAll(), which performs it as the chip does: the first byte
 *       written is the register, the next one is the value written to it; a read reads from the
 *       register, which moves on at each byte. The chip holds the chip id, the status and the six
 *       bytes of the data, and answers at chipAddress only. A soft reset written to it sets its
 *       status to statusAfterReset, as the chip of the bench, whose NVM is ready once reset.
 */
class FakeBmp581Bus : public i2c::AbsI2cBus
{
  public:
    static constexpr std::uint8_t CHIP_ID_REGISTER = 0x01;
    static constexpr std::uint8_t DATA_REGISTER = 0x1D;
    static constexpr std::uint8_t STATUS_REGISTER = 0x28;
    static constexpr std::uint8_t CMD_REGISTER = 0x7E;
    static constexpr std::uint8_t SOFT_RESET = 0xB6; ///< Written to CMD_REGISTER
    /** @brief The bytes from DATA_REGISTER: 3 of temperature, 3 of pressure */
    static constexpr std::size_t DATA_SIZE = 6;

    [[nodiscard]] StartResult start(const i2c::I2cTransfer &transfer,
                                    i2c::AbsI2cListener &listener) override
    {
        if (m_pending.has_value() || (busyFrom.has_value() && starts >= *busyFrom))
        {
            return StartResult::BUSY;
        }
        ++starts;
        if (endBeforeStartReturns)
        {
            // An interrupt that preempts the task right after the transfer started.
            listener.onTransferDone(perform(transfer));
            return StartResult::OK;
        }
        m_pending = Pending{.transfer = transfer, .listener = &listener};
        return StartResult::OK;
    }

    void abort() override
    {
        ++aborts;
        m_pending.reset();
    }

    [[nodiscard]] RecoverResult recover() override
    {
        ++recovers;
        return recoverResult;
    }

    /** @brief Perform the transfers held, one after the other, each ended to its listener, which
     *         may start the next */
    void completeAll()
    {
        while (m_pending.has_value())
        {
            const Pending pending = *m_pending;
            m_pending.reset();
            pending.listener->onTransferDone(perform(pending.transfer));
        }
    }

    /** @brief Whether a transfer is held */
    [[nodiscard]] bool pending() const
    {
        return m_pending.has_value();
    }

    std::optional<std::uint8_t> chipAddress{0x47};  ///< Where the chip answers; empty: nowhere
    std::uint8_t chipId{0x50};                      ///< CHIP_ID
    std::uint8_t status{0x02};                      ///< STATUS: NVM ready, no error
    std::uint8_t statusAfterReset{0x02};            ///< STATUS once a soft reset is written
    std::array<std::uint8_t, DATA_SIZE> data{};     ///< From DATA_REGISTER: temperature, pressure
    RecoverResult recoverResult{RecoverResult::OK}; ///< What recover() returns
    std::optional<i2c::TransferResult> failNext;    ///< The result of the next transfer, if set
    std::optional<int> busyFrom;                    ///< start() is BUSY once this many started
    bool endBeforeStartReturns{false};              ///< The end is told inside start()
    std::vector<RegisterWrite> writes;              ///< The registers written, in order
    std::vector<std::uint8_t> addressesTried;       ///< The address of each transfer, in order
    int starts{0};                                  ///< How many transfers were started
    int recovers{0};                                ///< How many times recover() was called
    int aborts{0};                                  ///< How many times abort() was called

  private:
    struct Pending
    {
        i2c::I2cTransfer transfer;
        i2c::AbsI2cListener *listener;
    };

    /** @brief What the chip does with a transfer */
    i2c::TransferResult perform(const i2c::I2cTransfer &transfer)
    {
        addressesTried.push_back(transfer.address);
        if (failNext.has_value())
        {
            const i2c::TransferResult result = *failNext;
            failNext.reset();
            return result;
        }
        if (!chipAddress.has_value() || transfer.address != *chipAddress)
        {
            return i2c::TransferResult::NACK;
        }
        std::uint8_t reg = transfer.write.empty() ? 0 : transfer.write[0];
        if (transfer.write.size() > 1)
        {
            writes.push_back({transfer.address, reg, transfer.write[1]});
            if (reg == CMD_REGISTER && transfer.write[1] == SOFT_RESET)
            {
                status = statusAfterReset;
            }
        }
        for (std::uint8_t &byte : transfer.read)
        {
            byte = registerAt(reg);
            ++reg;
        }
        return i2c::TransferResult::OK;
    }

    [[nodiscard]] std::uint8_t registerAt(std::uint8_t reg) const
    {
        if (reg == CHIP_ID_REGISTER)
        {
            return chipId;
        }
        if (reg == STATUS_REGISTER)
        {
            return status;
        }
        if (reg >= DATA_REGISTER && reg < DATA_REGISTER + data.size())
        {
            return data[reg - DATA_REGISTER];
        }
        return 0;
    }

    std::optional<Pending> m_pending;
};

} // namespace quadrille::baro
