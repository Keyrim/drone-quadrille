#include "imu/services/gy86_backend.hpp"

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/types/transfer_result.hpp"
#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_data_ready_pin.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/types/step_result.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>

namespace quadrille::imu
{

namespace
{

    constexpr std::uint8_t MPU_ADDRESS = 0x68;
    constexpr std::uint8_t COMPASS_ADDRESS = 0x1E;

    constexpr std::uint8_t WHO_AM_I = 0x75;
    constexpr std::uint8_t WHO_AM_I_VALUE = 0x68;
    constexpr std::uint8_t ACCEL_XOUT_H = 0x3B;
    constexpr std::uint8_t COMPASS_DATA_X = 0x03;
    constexpr std::uint8_t COMPASS_IDENTITY = 0x0A;
    constexpr std::array<std::uint8_t, 3> COMPASS_IDENTITY_VALUE{'H', '4', '3'};

    /** @brief The registers written by a configure, in order; the read of the identity of the
     *         compass is the entry with no value */
    struct Entry
    {
        std::uint8_t address;
        std::uint8_t reg;
        std::uint8_t value;
        bool isIdentity;
    };

    constexpr std::array<Entry, 12> CONFIGURE{{
        {.address = MPU_ADDRESS,
         .reg = 0x6B,
         .value = 0x01,
         .isIdentity = false}, // PWR_MGMT_1: awake, clocked by the X gyroscope
        {.address = MPU_ADDRESS,
         .reg = 0x19,
         .value = 0x00,
         .isIdentity = false}, // SMPLRT_DIV: 1 kHz, with the filter on
        {.address = MPU_ADDRESS,
         .reg = 0x1A,
         .value = 0x01,
         .isIdentity = false}, // CONFIG: filter about 188 Hz
        {.address = MPU_ADDRESS,
         .reg = 0x1B,
         .value = 0x18,
         .isIdentity = false}, // GYRO_CONFIG: +-2000 deg/s
        {.address = MPU_ADDRESS,
         .reg = 0x1C,
         .value = 0x18,
         .isIdentity = false}, // ACCEL_CONFIG: +-16 g
        {.address = MPU_ADDRESS,
         .reg = 0x6A,
         .value = 0x00,
         .isIdentity = false}, // USER_CTRL: its I2C master off, for the bypass
        // INT_PIN_CFG: INT active high, push-pull, a pulse; INT_RD_CLEAR, so that the read of the
        // data clears INT_STATUS, which nothing reads: a status never cleared might hold the next
        // pulse back; the bypass, for the HMC5883L.
        {.address = MPU_ADDRESS, .reg = 0x37, .value = 0x12, .isIdentity = false},
        {.address = COMPASS_ADDRESS,
         .reg = COMPASS_IDENTITY,
         .value = 0,
         .isIdentity = true}, // its identity
        {.address = COMPASS_ADDRESS,
         .reg = 0x00,
         .value = 0x18,
         .isIdentity = false}, // CRA: 75 Hz, one sample
        {.address = COMPASS_ADDRESS,
         .reg = 0x01,
         .value = 0x20,
         .isIdentity = false}, // CRB: +-1.3 Ga, 1090 LSB/Ga
        {.address = COMPASS_ADDRESS,
         .reg = 0x02,
         .value = 0x00,
         .isIdentity = false}, // MODE: measures on its own
        {.address = MPU_ADDRESS,
         .reg = 0x38,
         .value = 0x01,
         .isIdentity = false}, // INT_ENABLE: the data ready, last
    }};

    constexpr std::size_t LAST_ENTRY = CONFIGURE.size() - 1;

    constexpr float GRAVITY = 9.80665F;
    constexpr float ACCEL_LSB_PER_G = 2048.0F;       // +-16 g
    constexpr float GYRO_LSB_PER_DPS = 16.4F;        // +-2000 deg/s
    constexpr float COMPASS_LSB_PER_GAUSS = 1090.0F; // +-1.3 Ga
    constexpr float MICROTESLA_PER_GAUSS = 100.0F;
    constexpr std::int16_t COMPASS_OVERFLOW = -4096;
    constexpr float DEGREES_TO_RADIANS = std::numbers::pi_v<float> / 180.0F;

    /**
     * @brief The axes of the compass in those of the MPU-6050: row i gives the axis i of the
     *        MPU-6050 from the axes X, Y, Z of the compass
     * @note The identity until the bench says otherwise.
     */
    constexpr std::array<std::array<float, 3>, 3> COMPASS_TO_MPU{{
        {1.0F, 0.0F, 0.0F},
        {0.0F, 1.0F, 0.0F},
        {0.0F, 0.0F, 1.0F},
    }};

    constexpr std::uint16_t BITS_PER_BYTE = 8;

    /** @brief A big-endian int16_t at an offset */
    std::int16_t int16At(std::span<const std::uint8_t> bytes, std::size_t offset)
    {
        return static_cast<std::int16_t>(static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(bytes[offset]) << BITS_PER_BYTE) | bytes[offset + 1]));
    }

    constexpr std::size_t ACCEL_OFFSET = 0; // then the temperature, at 6
    constexpr std::size_t GYRO_OFFSET = 8;
    constexpr std::size_t AXIS_SIZE = 2;

    /** @brief Three big-endian int16_t from an offset, each times a scale, as X, Y, Z */
    Vector3 vectorAt(std::span<const std::uint8_t> bytes, std::size_t offset, float scale)
    {
        return Vector3{
            .x = static_cast<float>(int16At(bytes, offset)) * scale,
            .y = static_cast<float>(int16At(bytes, offset + AXIS_SIZE)) * scale,
            .z = static_cast<float>(int16At(bytes, offset + (2 * AXIS_SIZE))) * scale,
        };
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

Gy86Backend::Gy86Backend(i2c::AbsI2cBus &bus, AbsDataReadyPin &dataReady)
    : m_bus(bus),
      m_dataReady(dataReady)
{
}

AbsImuBackend::StartResult Gy86Backend::start(AbsImuBackendListener &listener)
{
    m_listener = &listener;
    if (m_dataReady.start(*this) != AbsDataReadyPin::StartResult::OK)
    {
        return StartResult::NO_DATA_READY;
    }
    return StartResult::OK;
}

StepResult Gy86Backend::probe()
{
    if (m_bus.recover() != i2c::AbsI2cBus::RecoverResult::OK)
    {
        return StepResult::BUS_STUCK;
    }
    m_command[0] = WHO_AM_I;
    const i2c::I2cTransfer transfer{
        .address = MPU_ADDRESS,
        .write = std::span<const std::uint8_t>(m_command.data(), 1),
        .read = std::span<std::uint8_t>(m_identityRx.data(), 1),
    };
    // The step is set before the bus starts: its end may be told as soon as start() has run.
    m_step = Step::PROBE;
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        m_step = Step::NONE;
        return StepResult::BUS_ERROR;
    }
    return StepResult::OK;
}

StepResult Gy86Backend::configure()
{
    m_readCount = 0;
    m_compassValid = false;
    m_compassResult = StepResult::OK;
    m_compassConfigured = false;
    m_step = Step::CONFIGURE;
    m_entry = 0;
    const Entry &entry = CONFIGURE[0];
    m_command = {entry.reg, entry.value};
    const i2c::I2cTransfer transfer{
        .address = entry.address,
        .write = std::span<const std::uint8_t>(m_command.data(), 2),
        .read = {},
    };
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        m_step = Step::NONE;
        return StepResult::BUS_ERROR;
    }
    return StepResult::OK;
}

StepResult Gy86Backend::read()
{
    m_command[0] = ACCEL_XOUT_H;
    const i2c::I2cTransfer transfer{
        .address = MPU_ADDRESS,
        .write = std::span<const std::uint8_t>(m_command.data(), 1),
        .read = std::span<std::uint8_t>(m_mpuRx),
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

void Gy86Backend::abort()
{
    m_bus.abort();
    m_step = Step::NONE;
}

void Gy86Backend::onDataReady()
{
    m_listener->onDataReady();
}

void Gy86Backend::finish(StepResult result)
{
    m_step = Step::NONE;
    m_listener->onStepDone(result);
}

void Gy86Backend::onTransferDone(i2c::TransferResult result)
{
    const Step step = m_step.load();
    switch (step)
    {
        case Step::PROBE:
            if (result != i2c::TransferResult::OK)
            {
                finish(toStepResult(result));
            }
            else
            {
                finish(m_identityRx[0] == WHO_AM_I_VALUE ? StepResult::OK
                                                         : StepResult::WRONG_DEVICE);
            }
            break;
        case Step::CONFIGURE:
            configureNext(result);
            break;
        case Step::READ:
            if (result != i2c::TransferResult::OK)
            {
                finish(toStepResult(result));
                break;
            }
            m_mpuRaw = m_mpuRx;
            ++m_readCount;
            if (isTurn() && m_compassConfigured)
            {
                startCompass();
            }
            else
            {
                finish(StepResult::OK);
            }
            break;
        case Step::COMPASS:
            m_compassResult = toStepResult(result);
            m_compassValid = result == i2c::TransferResult::OK;
            if (m_compassValid)
            {
                m_compassRaw = m_compassRx;
            }
            finish(StepResult::OK);
            break;
        case Step::NONE:
            break;
    }
}

void Gy86Backend::configureNext(i2c::TransferResult result)
{
    const Entry &entry = CONFIGURE[m_entry];
    const bool isCompass = entry.address == COMPASS_ADDRESS;
    std::size_t next = m_entry + 1;

    if (result != i2c::TransferResult::OK)
    {
        if (!isCompass)
        {
            finish(toStepResult(result));
            return;
        }
        m_compassResult = toStepResult(result);
        next = LAST_ENTRY;
    }
    else if (entry.isIdentity && m_identityRx != COMPASS_IDENTITY_VALUE)
    {
        m_compassResult = StepResult::WRONG_DEVICE;
        next = LAST_ENTRY;
    }

    if (next >= CONFIGURE.size())
    {
        m_compassConfigured = m_compassResult == StepResult::OK;
        finish(StepResult::OK);
        return;
    }
    startEntry(next);
}

void Gy86Backend::startEntry(std::size_t index)
{
    m_entry = index;
    const Entry &entry = CONFIGURE[index];
    i2c::I2cTransfer transfer{};
    if (entry.isIdentity)
    {
        m_command[0] = entry.reg;
        transfer = {
            .address = entry.address,
            .write = std::span<const std::uint8_t>(m_command.data(), 1),
            .read = std::span<std::uint8_t>(m_identityRx),
        };
    }
    else
    {
        m_command = {entry.reg, entry.value};
        transfer = {
            .address = entry.address,
            .write = std::span<const std::uint8_t>(m_command.data(), 2),
            .read = {},
        };
    }
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        finish(StepResult::BUS_ERROR);
    }
}

bool Gy86Backend::isTurn() const
{
    return m_readCount >= COMPASS_FIRST_READ && m_readCount % COMPASS_EVERY == 0;
}

void Gy86Backend::startCompass()
{
    m_step = Step::COMPASS;
    m_command[0] = COMPASS_DATA_X;
    const i2c::I2cTransfer transfer{
        .address = COMPASS_ADDRESS,
        .write = std::span<const std::uint8_t>(m_command.data(), 1),
        .read = std::span<std::uint8_t>(m_compassRx),
    };
    if (m_bus.start(transfer, *this) != i2c::AbsI2cBus::StartResult::OK)
    {
        // A failure of the compass, not of the step: the sample of the MPU-6050 already read is
        // kept.
        m_compassResult = StepResult::BUS_ERROR;
        m_compassValid = false;
        finish(StepResult::OK);
    }
}

ImuMeasures Gy86Backend::measures() const
{
    ImuMeasures measures;

    measures.acceleration = vectorAt(m_mpuRaw, ACCEL_OFFSET, GRAVITY / ACCEL_LSB_PER_G);
    measures.angularRate = vectorAt(m_mpuRaw, GYRO_OFFSET, DEGREES_TO_RADIANS / GYRO_LSB_PER_DPS);

    if (m_compassValid && m_compassResult == StepResult::OK)
    {
        // The HMC5883L gives X, Z, Y.
        const std::int16_t rawX = int16At(m_compassRaw, 0);
        const std::int16_t rawZ = int16At(m_compassRaw, AXIS_SIZE);
        const std::int16_t rawY = int16At(m_compassRaw, (2 * AXIS_SIZE));
        if (rawX != COMPASS_OVERFLOW && rawY != COMPASS_OVERFLOW && rawZ != COMPASS_OVERFLOW)
        {
            constexpr float SCALE = MICROTESLA_PER_GAUSS / COMPASS_LSB_PER_GAUSS;
            const std::array<float, 3> field{static_cast<float>(rawX) * SCALE,
                                             static_cast<float>(rawY) * SCALE,
                                             static_cast<float>(rawZ) * SCALE};
            std::array<float, 3> mapped{};
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t column = 0; column < 3; ++column)
                {
                    mapped[row] += COMPASS_TO_MPU[row][column] * field[column];
                }
            }
            measures.magneticField = Vector3{.x = mapped[0], .y = mapped[1], .z = mapped[2]};
        }
    }
    return measures;
}

StepResult Gy86Backend::compassResult() const
{
    return m_compassResult;
}

} // namespace quadrille::imu
