#include "baro/services/bmp581_backend.hpp"

#include "baro/models/baro_measures.hpp"
#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/types/step_result.hpp"
#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/types/transfer_result.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::baro
{

namespace
{

    constexpr std::uint8_t ADDRESS_PRIMARY = 0x47;   // The address of the chip
    constexpr std::uint8_t ADDRESS_SECONDARY = 0x46; // Its address with its jumper

    constexpr std::uint8_t CHIP_ID = 0x01;
    constexpr std::uint8_t CHIP_ID_BMP581 = 0x50;
    constexpr std::uint8_t CHIP_ID_BMP581_B = 0x51;
    constexpr std::uint8_t STATUS = 0x28;
    constexpr std::uint8_t STATUS_NVM_READY = 0x02; // Must be set
    constexpr std::uint8_t STATUS_NVM_ERROR = 0x04; // Must be clear
    constexpr std::uint8_t CMD = 0x7E;
    constexpr std::uint8_t CMD_SOFT_RESET = 0xB6; // Written to CMD: the chip resets, in 2 ms
    constexpr std::uint8_t TEMP_DATA_XLSB = 0x1D; // Then its LSB and MSB, then the pressure's

    /** @brief A register written by a configure */
    struct Entry
    {
        std::uint8_t reg;
        std::uint8_t value;
    };

    constexpr std::array<Entry, 4> CONFIGURE{{
        {.reg = 0x37, .value = 0x80}, // ODR_CONFIG: standby, deep standby off
        {.reg = 0x31, .value = 0x00}, // DSP_IIR: both IIR filters bypassed
        // OSR_CONFIG: the pressure on (0x40), its oversampling x64 (6 << 3), the temperature's x4
        // (2).
        {.reg = 0x36, .value = 0x72},
        // ODR_CONFIG: deep standby off (0x80), 50 Hz (0x0F << 2), the normal mode (1).
        {.reg = 0x37, .value = 0xBD},
    }};

    constexpr std::size_t LAST_ENTRY = CONFIGURE.size() - 1;

    constexpr std::uint8_t NO_DATA_BYTE = 0x7F; // The three bytes of a measure of a chip reset
    constexpr std::size_t TEMPERATURE_OFFSET = 0;
    constexpr std::size_t PRESSURE_OFFSET = 3;

    constexpr float TEMPERATURE_LSB_PER_DEGREE = 65536.0F; // signed 24 bits
    constexpr float PRESSURE_LSB_PER_PASCAL = 64.0F;       // unsigned 24 bits

    constexpr std::uint32_t BITS_PER_BYTE = 8;
    constexpr std::uint32_t SIGN_BIT = 0x800000;
    constexpr std::uint32_t RANGE = 0x1000000;

    /** @brief The 24 bits, least significant byte first, at an offset */
    std::uint32_t uint24At(std::span<const std::uint8_t> bytes, std::size_t offset)
    {
        return static_cast<std::uint32_t>(bytes[offset]) |
               (static_cast<std::uint32_t>(bytes[offset + 1]) << BITS_PER_BYTE) |
               (static_cast<std::uint32_t>(bytes[offset + 2]) << (2 * BITS_PER_BYTE));
    }

    /** @brief Whether the three bytes of a measure at an offset are those of a chip reset */
    bool holdsNoData(std::span<const std::uint8_t> bytes, std::size_t offset)
    {
        return bytes[offset] == NO_DATA_BYTE && bytes[offset + 1] == NO_DATA_BYTE &&
               bytes[offset + 2] == NO_DATA_BYTE;
    }

    /** @brief The result of a step from the one of a transfer */
    StepResult toStepResult(i2c::TransferResult result)
    {
        switch (result)
        {
            case i2c::TransferResult::OK:
                return StepResult::OK;
            case i2c::TransferResult::NACK:
                return StepResult::NO_ANSWER;
            case i2c::TransferResult::BUS_ERROR:
                break;
        }
        return StepResult::BUS_ERROR;
    }

} // namespace

Bmp581Backend::Bmp581Backend(i2c::AbsI2cBus &bus)
    : m_bus(bus)
{
}

void Bmp581Backend::start(AbsBaroBackendListener &listener)
{
    m_listener = &listener;
}

StepResult Bmp581Backend::probe()
{
    if (m_bus.recover() != i2c::AbsI2cBus::RecoverResult::OK)
    {
        return StepResult::BUS_STUCK;
    }
    m_address = 0;
    m_candidate = ADDRESS_PRIMARY;
    m_command[0] = CHIP_ID;
    const i2c::I2cTransfer transfer{
        .address = m_candidate,
        .write = std::span<const std::uint8_t>(m_command.data(), 1),
        .read = std::span<std::uint8_t>(&m_idRx, 1),
    };
    // The step is set before the bus starts: its end may be told as soon as start() has run.
    m_step = Step::PROBE_ID;
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        m_step = Step::NONE;
        return StepResult::BUS_ERROR;
    }
    return StepResult::OK;
}

StepResult Bmp581Backend::configure()
{
    if (!address().has_value())
    {
        return StepResult::NO_ANSWER; // No probe ended OK: no chip is known
    }
    m_entry = 0;
    m_command = {CONFIGURE[0].reg, CONFIGURE[0].value};
    const i2c::I2cTransfer transfer{
        .address = m_address,
        .write = std::span<const std::uint8_t>(m_command.data(), 2),
        .read = {},
    };
    m_step = Step::CONFIGURE;
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        m_step = Step::NONE;
        return StepResult::BUS_ERROR;
    }
    return StepResult::OK;
}

StepResult Bmp581Backend::read()
{
    if (!address().has_value())
    {
        return StepResult::NO_ANSWER; // No probe ended OK: no chip is known
    }
    m_command[0] = TEMP_DATA_XLSB;
    const i2c::I2cTransfer transfer{
        .address = m_address,
        .write = std::span<const std::uint8_t>(m_command.data(), 1),
        .read = std::span<std::uint8_t>(m_rx),
    };
    // The step is set before the bus starts: its end may be told as soon as start() has run.
    m_step = Step::READ;
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        m_step = Step::NONE;
        return StepResult::BUS_ERROR;
    }
    return StepResult::OK;
}

void Bmp581Backend::abort()
{
    m_bus.abort();
    m_step = Step::NONE;
}

std::optional<std::uint8_t> Bmp581Backend::address() const
{
    const std::uint8_t address = m_address;
    return address == 0 ? std::nullopt : std::optional<std::uint8_t>(address);
}

void Bmp581Backend::finish(StepResult result)
{
    m_step = Step::NONE;
    m_listener->onStepDone(result);
}

void Bmp581Backend::onTransferDone(i2c::TransferResult result)
{
    switch (m_step.load())
    {
        case Step::PROBE_ID:
            probeIdDone(result);
            break;
        case Step::PROBE_STATUS:
            probeStatusDone(result);
            break;
        case Step::PROBE_RESET:
            probeResetDone(result);
            break;
        case Step::CONFIGURE:
            configureDone(result);
            break;
        case Step::READ:
            readDone(result);
            break;
        case Step::NONE:
            break;
    }
}

void Bmp581Backend::startProbeRead(std::uint8_t address,
                                   std::uint8_t reg,
                                   std::uint8_t &destination)
{
    m_candidate = address;
    m_command[0] = reg;
    const i2c::I2cTransfer transfer{
        .address = address,
        .write = std::span<const std::uint8_t>(m_command.data(), 1),
        .read = std::span<std::uint8_t>(&destination, 1),
    };
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        finish(StepResult::BUS_ERROR);
    }
}

void Bmp581Backend::probeIdDone(i2c::TransferResult result)
{
    if (result == i2c::TransferResult::NACK && m_candidate == ADDRESS_PRIMARY)
    {
        startProbeRead(ADDRESS_SECONDARY, CHIP_ID, m_idRx);
        return;
    }
    if (result != i2c::TransferResult::OK)
    {
        finish(toStepResult(result));
        return;
    }
    if (m_idRx != CHIP_ID_BMP581 && m_idRx != CHIP_ID_BMP581_B)
    {
        finish(StepResult::WRONG_DEVICE);
        return;
    }
    m_step = Step::PROBE_STATUS;
    startProbeRead(m_candidate, STATUS, m_statusRx);
}

void Bmp581Backend::probeStatusDone(i2c::TransferResult result)
{
    if (result != i2c::TransferResult::OK)
    {
        finish(toStepResult(result));
        return;
    }
    if ((m_statusRx & STATUS_NVM_READY) == 0 || (m_statusRx & STATUS_NVM_ERROR) != 0)
    {
        // A chip just powered shows its NVM not ready until a soft reset: the next probe, after
        // RETRY_DELAY, finds it ready.
        m_step = Step::PROBE_RESET;
        m_command = {CMD, CMD_SOFT_RESET};
        const i2c::I2cTransfer transfer{
            .address = m_candidate,
            .write = std::span<const std::uint8_t>(m_command.data(), 2),
            .read = {},
        };
        if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
        {
            finish(StepResult::BUS_ERROR);
        }
        return;
    }
    m_address = m_candidate;
    finish(StepResult::OK);
}

void Bmp581Backend::probeResetDone(i2c::TransferResult result)
{
    finish(result == i2c::TransferResult::OK ? StepResult::NOT_READY : toStepResult(result));
}

void Bmp581Backend::configureDone(i2c::TransferResult result)
{
    if (result != i2c::TransferResult::OK)
    {
        finish(toStepResult(result));
        return;
    }
    if (m_entry == LAST_ENTRY)
    {
        finish(StepResult::OK);
        return;
    }
    startEntry(m_entry + 1);
}

void Bmp581Backend::startEntry(std::size_t index)
{
    m_entry = index;
    m_command = {CONFIGURE[index].reg, CONFIGURE[index].value};
    const i2c::I2cTransfer transfer{
        .address = m_address,
        .write = std::span<const std::uint8_t>(m_command.data(), 2),
        .read = {},
    };
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        finish(StepResult::BUS_ERROR);
    }
}

void Bmp581Backend::readDone(i2c::TransferResult result)
{
    if (result != i2c::TransferResult::OK)
    {
        finish(toStepResult(result));
        return;
    }
    if (holdsNoData(m_rx, TEMPERATURE_OFFSET) || holdsNoData(m_rx, PRESSURE_OFFSET))
    {
        finish(StepResult::NO_DATA);
        return;
    }
    m_raw = m_rx;
    m_valid = true;
    finish(StepResult::OK);
}

BaroMeasures Bmp581Backend::measures() const
{
    BaroMeasures measures;
    if (!m_valid)
    {
        return measures;
    }
    // The temperature is a signed 24-bit value, the pressure an unsigned one.
    const std::uint32_t rawTemperature = uint24At(m_raw, TEMPERATURE_OFFSET);
    float temperature = 0.0F;
    if ((rawTemperature & SIGN_BIT) != 0)
    {
        temperature = -static_cast<float>(RANGE - rawTemperature);
    }
    else
    {
        temperature = static_cast<float>(rawTemperature);
    }
    measures.temperature = temperature / TEMPERATURE_LSB_PER_DEGREE;
    measures.pressure =
        static_cast<float>(uint24At(m_raw, PRESSURE_OFFSET)) / PRESSURE_LSB_PER_PASCAL;
    return measures;
}

} // namespace quadrille::baro
