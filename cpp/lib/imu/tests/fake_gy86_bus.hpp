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

namespace quadrille::imu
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
 * @brief An I2C bus for the tests, with the two chips of the GY-86 on it: the MPU-6050 at 0x68
 *        and the HMC5883L at 0x1E
 * @note A transfer is held until completeAll(), which performs it as the chips do: the first byte
 *       written sets the register, the next ones are written from it, a read reads from it, the
 *       register moving on at each byte. The HMC5883L answers only while the MPU-6050 has its
 *       bypass on and its own I2C master off, as it does on the board.
 */
class FakeGy86Bus : public i2c::AbsI2cBus
{
  public:
    static constexpr std::uint8_t MPU_ADDRESS = 0x68;     ///< The MPU-6050
    static constexpr std::uint8_t COMPASS_ADDRESS = 0x1E; ///< The HMC5883L
    static constexpr std::size_t REGISTERS = 128;         ///< The registers of a chip

    FakeGy86Bus()
    {
        powerCycle();
    }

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
            // An interrupt that preempts the task right after the transfer started: see
            // endBeforeStartReturns.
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

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the defaults
    // of the datasheets, as they are written there.
    /** @brief Back to the registers of a chip that has just been powered */
    void powerCycle()
    {
        m_mpu.fill(0);
        m_mpu[PWR_MGMT_1] = 0x40; // asleep
        m_mpu[WHO_AM_I] = 0x68;
        m_compass.fill(0);
        m_compass[0x00] = 0x10; // CRA
        m_compass[0x01] = 0x20; // CRB
        m_compass[0x02] = 0x01; // MODE: idle
        m_compass[0x0A] = 'H';
        m_compass[0x0B] = '4';
        m_compass[0x0C] = '3';
        m_mpuPointer = 0;
        m_compassPointer = 0;
    }
    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

    /** @brief Perform the transfers held, one after the other, each ended to its listener, which
     *         may start the next */
    void completeAll()
    {
        while (m_pending.has_value())
        {
            completeOne();
        }
    }

    /** @brief Perform the transfer held, ended to its listener; the one its listener starts, if
     *         any, is held in turn */
    void completeOne()
    {
        if (!m_pending.has_value())
        {
            return;
        }
        const Pending pending = *m_pending;
        m_pending.reset();
        pending.listener->onTransferDone(perform(pending.transfer));
    }

    /** @brief Whether a transfer is held */
    [[nodiscard]] bool pending() const
    {
        return m_pending.has_value();
    }

    /** @brief The registers of the MPU-6050, for the test to read and to write */
    std::array<std::uint8_t, REGISTERS> &mpu()
    {
        return m_mpu;
    }

    /** @brief The registers of the HMC5883L, for the test to read and to write */
    std::array<std::uint8_t, REGISTERS> &compass()
    {
        return m_compass;
    }

    bool mpuPresent{true};                          ///< Absent: it does not acknowledge its address
    bool compassPresent{true};                      ///< Absent: it does not acknowledge its address
    RecoverResult recoverResult{RecoverResult::OK}; ///< What recover() returns
    std::vector<RegisterWrite> writes;              ///< The registers written, in order
    std::optional<int>
        busyFrom; ///< When set, start() is BUSY once this many transfers have started
    bool endBeforeStartReturns{false}; ///< The end of a transfer is told inside start(), which the
                                       ///< contract forbids: it stands in for an end told from an
                                       ///< interrupt before start() returns to its caller, which
                                       ///< the backend cannot tell apart
    int starts{0};                     ///< How many transfers were started
    int recovers{0};                   ///< How many times recover() was called
    int aborts{0};                     ///< How many times abort() was called

  private:
    static constexpr std::uint8_t PWR_MGMT_1 = 0x6B;
    static constexpr std::uint8_t WHO_AM_I = 0x75;
    static constexpr std::uint8_t USER_CTRL = 0x6A;
    static constexpr std::uint8_t INT_PIN_CFG = 0x37;
    static constexpr std::uint8_t I2C_MST_EN = 0x20;
    static constexpr std::uint8_t I2C_BYPASS_EN = 0x02;

    struct Pending
    {
        i2c::I2cTransfer transfer;
        i2c::AbsI2cListener *listener;
    };

    /** @brief What the chip at an address does with a transfer */
    i2c::TransferResult perform(const i2c::I2cTransfer &transfer)
    {
        std::array<std::uint8_t, REGISTERS> *registers = nullptr;
        std::uint8_t *pointer = nullptr;
        if (transfer.address == MPU_ADDRESS && mpuPresent)
        {
            registers = &m_mpu;
            pointer = &m_mpuPointer;
        }
        else if (transfer.address == COMPASS_ADDRESS && compassPresent &&
                 (m_mpu[INT_PIN_CFG] & I2C_BYPASS_EN) != 0 && (m_mpu[USER_CTRL] & I2C_MST_EN) == 0)
        {
            registers = &m_compass;
            pointer = &m_compassPointer;
        }
        if (registers == nullptr)
        {
            return i2c::TransferResult::NACK;
        }

        if (!transfer.write.empty())
        {
            *pointer = transfer.write[0] % REGISTERS;
            for (std::size_t i = 1; i < transfer.write.size(); ++i)
            {
                (*registers)[*pointer] = transfer.write[i];
                writes.push_back({transfer.address, *pointer, transfer.write[i]});
                *pointer = static_cast<std::uint8_t>((*pointer + 1) % REGISTERS);
            }
        }
        for (std::uint8_t &byte : transfer.read)
        {
            byte = (*registers)[*pointer];
            *pointer = static_cast<std::uint8_t>((*pointer + 1) % REGISTERS);
        }
        return i2c::TransferResult::OK;
    }

    std::array<std::uint8_t, REGISTERS> m_mpu{};
    std::array<std::uint8_t, REGISTERS> m_compass{};
    std::uint8_t m_mpuPointer{0};
    std::uint8_t m_compassPointer{0};
    std::optional<Pending> m_pending;
};

} // namespace quadrille::imu
