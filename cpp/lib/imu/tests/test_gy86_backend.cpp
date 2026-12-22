#include "fake_data_ready_pin.hpp"
#include "fake_gy86_bus.hpp"

#include "i2c/services/abs_i2c_bus.hpp"
#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_data_ready_pin.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/abs_imu_backend_listener.hpp"
#include "imu/services/gy86_backend.hpp"
#include "imu/types/step_result.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace quadrille::imu
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the registers
    // and the values of the datasheets are the point of these tests; they are written as they are.

    constexpr std::uint8_t MPU = 0x68;
    constexpr std::uint8_t COMPASS = 0x1E;
    constexpr double NEAR = 1e-4;
    constexpr std::uint32_t FIRST_TURN = 42; ///< The first read after a configure with the compass
    constexpr std::uint32_t TURN_EVERY = 14; ///< The reads from a turn of the compass to the next

    /** @brief The registers written by a configure, in order */
    const std::vector<RegisterWrite> CONFIGURE_WRITES{
        {MPU, 0x6B, 0x01},
        {MPU, 0x19, 0x00},
        {MPU, 0x1A, 0x01},
        {MPU, 0x1B, 0x18},
        {MPU, 0x1C, 0x18},
        {MPU, 0x6A, 0x00},
        {MPU, 0x37, 0x12},
        {COMPASS, 0x00, 0x18},
        {COMPASS, 0x01, 0x20},
        {COMPASS, 0x02, 0x00},
        {MPU, 0x38, 0x01},
    };

    /** @brief The value of a measure, a NaN vector when it is empty; the test checks it is there */
    Vector3 valueOf(const std::optional<Vector3> &measure)
    {
        constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
        return measure.has_value()
                   ? *measure
                   : Vector3{.x = NOT_A_NUMBER, .y = NOT_A_NUMBER, .z = NOT_A_NUMBER};
    }

    /** @brief Write a big-endian value in a register pair of a chip */
    void putInt16(std::array<std::uint8_t, FakeGy86Bus::REGISTERS> &registers,
                  std::size_t reg,
                  std::int16_t value)
    {
        registers[reg] = static_cast<std::uint8_t>((static_cast<std::uint16_t>(value)) >> 8U);
        registers[reg + 1] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(value) & 0xFFU);
    }

    /** @brief A listener that keeps the step results and counts the data readies */
    class StepListener final : public AbsImuBackendListener
    {
      public:
        void onDataReady() override
        {
            ++dataReadies;
        }

        void onStepDone(StepResult result) override
        {
            results.push_back(result);
        }

        std::vector<StepResult> results;
        int dataReadies{0};
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class Gy86BackendTest : public ::testing::Test
    {
      protected:
        Gy86BackendTest()
        {
            EXPECT_EQ(m_backend.start(m_listener), AbsImuBackend::StartResult::OK);
        }

        /** @brief Run a step to its end */
        void run(StepResult started)
        {
            ASSERT_EQ(started, StepResult::OK);
            m_bus.completeAll();
        }

        /** @brief Run a configure, expecting it to end OK */
        void configure()
        {
            const std::size_t before = m_listener.results.size();
            run(m_backend.configure());
            ASSERT_EQ(m_listener.results.size(), before + 1);
            ASSERT_EQ(m_listener.results.back(), StepResult::OK);
        }

        /** @brief Run a read, expecting it to end OK */
        void read()
        {
            const std::size_t before = m_listener.results.size();
            run(m_backend.read());
            ASSERT_EQ(m_listener.results.size(), before + 1);
            ASSERT_EQ(m_listener.results.back(), StepResult::OK);
        }

        /** @brief Run reads, expecting each one to end OK */
        void readTimes(std::uint32_t count)
        {
            for (std::uint32_t i = 0; i < count; ++i)
            {
                read();
            }
        }

        /** @brief Run reads, expecting each one to end OK, and count the transfers they start */
        int transfersOf(std::uint32_t count)
        {
            const int before = m_bus.starts;
            readTimes(count);
            return m_bus.starts - before;
        }

        FakeGy86Bus m_bus;
        FakeDataReadyPin m_pin;
        StepListener m_listener;
        Gy86Backend m_backend{m_bus, m_pin};
    };

    TEST_F(Gy86BackendTest, StartStartsThePin)
    {
        EXPECT_EQ(m_pin.starts, 1);

        FakeDataReadyPin failing;
        failing.startResult = AbsDataReadyPin::StartResult::FAILED;
        Gy86Backend other(m_bus, failing);
        EXPECT_EQ(other.start(m_listener), AbsImuBackend::StartResult::NO_DATA_READY);
    }

    TEST_F(Gy86BackendTest, ProbeFindsTheMpu6050)
    {
        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::OK});
        EXPECT_EQ(m_bus.recovers, 1);
    }

    TEST_F(Gy86BackendTest, ProbeOfASilentBus)
    {
        m_bus.mpuPresent = false;

        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::NO_ANSWER});
    }

    TEST_F(Gy86BackendTest, ProbeOfAnotherChip)
    {
        m_bus.mpu()[0x75] = 0x72;

        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::WRONG_DEVICE});
    }

    TEST_F(Gy86BackendTest, ProbeOfAStuckBus)
    {
        m_bus.recoverResult = i2c::AbsI2cBus::RecoverResult::STUCK;

        EXPECT_EQ(m_backend.probe(), StepResult::BUS_STUCK);

        EXPECT_EQ(m_bus.starts, 0);
        EXPECT_TRUE(m_listener.results.empty());
    }

    TEST_F(Gy86BackendTest, ProbeWithABusyBusFailsAtOnce)
    {
        run(m_backend.probe());
        m_listener.results.clear();
        ASSERT_EQ(m_backend.read(), StepResult::OK);

        EXPECT_EQ(m_backend.probe(), StepResult::BUS_ERROR);
        EXPECT_TRUE(m_listener.results.empty());
    }

    TEST_F(Gy86BackendTest, ConfigureWritesTheRegisters)
    {
        configure();

        EXPECT_EQ(m_bus.writes, CONFIGURE_WRITES);
    }

    TEST_F(Gy86BackendTest, ConfigureWithoutTheCompassSucceeds)
    {
        m_bus.compassPresent = false;

        configure();

        EXPECT_EQ(m_backend.compassResult(), StepResult::NO_ANSWER);
        ASSERT_FALSE(m_bus.writes.empty());
        EXPECT_EQ(m_bus.writes.back(), (RegisterWrite{MPU, 0x38, 0x01}));
        EXPECT_EQ(m_bus.writes.size(), 8U); // the seven of the MPU-6050, then INT_ENABLE
    }

    TEST_F(Gy86BackendTest, ConfigureFindsAnotherCompass)
    {
        m_bus.compass()[0x0A] = 'X';
        m_bus.compass()[0x0B] = 'Y';
        m_bus.compass()[0x0C] = 'Z';

        configure();

        EXPECT_EQ(m_backend.compassResult(), StepResult::WRONG_DEVICE);
        EXPECT_EQ(m_bus.writes.size(), 8U);
        EXPECT_EQ(m_bus.writes.back(), (RegisterWrite{MPU, 0x38, 0x01}));
    }

    TEST_F(Gy86BackendTest, ConfigureFailsWithTheMpu6050)
    {
        m_bus.mpuPresent = false;

        run(m_backend.configure());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::NO_ANSWER});
        EXPECT_TRUE(m_bus.writes.empty());
    }

    TEST_F(Gy86BackendTest, CompassResultIsOkUntilTheCompassIsTried)
    {
        EXPECT_EQ(m_backend.compassResult(), StepResult::OK);
    }

    TEST_F(Gy86BackendTest, ReadConvertsToUnits)
    {
        configure();
        putInt16(m_bus.mpu(), 0x3B, 2048);     // acceleration X
        putInt16(m_bus.mpu(), 0x43, 164);      // angular rate X
        putInt16(m_bus.compass(), 0x03, 1090); // field X
        putInt16(m_bus.compass(), 0x05, 0);    // field Z
        putInt16(m_bus.compass(), 0x07, -545); // field Y

        readTimes(FIRST_TURN);

        const ImuMeasures measures = m_backend.measures();
        ASSERT_TRUE(measures.acceleration.has_value());
        ASSERT_TRUE(measures.angularRate.has_value());
        ASSERT_TRUE(m_backend.magneticField().has_value());
        EXPECT_NEAR(valueOf(measures.acceleration).x, 9.80665, NEAR);
        EXPECT_NEAR(valueOf(measures.acceleration).y, 0.0, NEAR);
        EXPECT_NEAR(valueOf(measures.angularRate).x, 0.174533, NEAR);
        EXPECT_NEAR(valueOf(measures.angularRate).y, 0.0, NEAR);
        EXPECT_NEAR(valueOf(m_backend.magneticField()).x, 100.0, NEAR);
        EXPECT_NEAR(valueOf(m_backend.magneticField()).y, -50.0, NEAR);
        EXPECT_NEAR(valueOf(m_backend.magneticField()).z, 0.0, NEAR);
    }

    TEST_F(Gy86BackendTest, ReadOrdersTheAxesOfTheChips)
    {
        configure();
        putInt16(m_bus.mpu(), 0x3B, 2048); // acceleration X, Y, Z
        putInt16(m_bus.mpu(), 0x3D, 4096);
        putInt16(m_bus.mpu(), 0x3F, -2048);
        putInt16(m_bus.mpu(), 0x43, 164); // angular rate X, Y, Z
        putInt16(m_bus.mpu(), 0x45, 328);
        putInt16(m_bus.mpu(), 0x47, -164);
        putInt16(m_bus.compass(), 0x03, 109); // field X, Z, Y
        putInt16(m_bus.compass(), 0x05, 218);
        putInt16(m_bus.compass(), 0x07, 327);

        readTimes(FIRST_TURN);

        const ImuMeasures measures = m_backend.measures();
        ASSERT_TRUE(measures.acceleration.has_value());
        EXPECT_NEAR(valueOf(measures.acceleration).y, 2 * 9.80665, NEAR);
        EXPECT_NEAR(valueOf(measures.acceleration).z, -9.80665, NEAR);
        ASSERT_TRUE(measures.angularRate.has_value());
        EXPECT_NEAR(valueOf(measures.angularRate).y, 2 * 0.174533, NEAR);
        EXPECT_NEAR(valueOf(measures.angularRate).z, -0.174533, NEAR);
        ASSERT_TRUE(m_backend.magneticField().has_value());
        EXPECT_NEAR(valueOf(m_backend.magneticField()).x, 10.0, NEAR);
        EXPECT_NEAR(valueOf(m_backend.magneticField()).z, 20.0, NEAR);
        EXPECT_NEAR(valueOf(m_backend.magneticField()).y, 30.0, NEAR);
    }

    TEST_F(Gy86BackendTest, TheCompassIsReadAt42ThenEvery14)
    {
        configure();

        // One transfer for the MPU-6050, one more for the compass at its turns: 42, 56 and 70.
        EXPECT_EQ(transfersOf(41), 41);
        EXPECT_EQ(transfersOf(1), 2);
        EXPECT_EQ(transfersOf(13), 13);
        EXPECT_EQ(transfersOf(1), 2);
        EXPECT_EQ(transfersOf(13), 13);
        EXPECT_EQ(transfersOf(1), 2);
    }

    TEST_F(Gy86BackendTest, OnlyATurnIsToldAsOne)
    {
        configure();
        EXPECT_FALSE(m_backend.isCompassTurn());

        for (std::uint32_t i = 1; i <= 60; ++i)
        {
            read();
            EXPECT_EQ(m_backend.isCompassTurn(), i == 42 || i == 56) << "read " << i;
        }
    }

    TEST_F(Gy86BackendTest, AnAbortedCompassReadDoesNotMoveTheTurns)
    {
        configure();
        readTimes(41);
        ASSERT_EQ(m_backend.read(), StepResult::OK);
        m_bus.completeOne(); // the MPU-6050; the read of the compass is held
        ASSERT_TRUE(m_bus.pending());
        m_backend.abort();

        for (std::uint32_t i = 43; i <= 56; ++i)
        {
            read();
            EXPECT_EQ(m_backend.isCompassTurn(), i == 56) << "read " << i;
        }
    }

    TEST_F(Gy86BackendTest, TheTurnsStartAgainAfterAConfigure)
    {
        configure();
        readTimes(56);
        ASSERT_TRUE(m_backend.isCompassTurn());

        configure();

        // Nothing of before the configure is left.
        EXPECT_FALSE(m_backend.isCompassTurn());
        EXPECT_FALSE(m_backend.magneticField().has_value());
        EXPECT_EQ(transfersOf(41), 41);
        EXPECT_EQ(transfersOf(1), 2);
    }

    TEST_F(Gy86BackendTest, AFailedReadDelaysTheTurn)
    {
        configure();
        readTimes(41);
        m_bus.mpuPresent = false;
        run(m_backend.read());
        ASSERT_EQ(m_listener.results.back(), StepResult::NO_ANSWER);
        m_bus.mpuPresent = true;

        EXPECT_EQ(transfersOf(1), 2);
    }

    TEST_F(Gy86BackendTest, TheFieldIsKeptBetweenCompassReads)
    {
        configure();
        putInt16(m_bus.compass(), 0x03, 1090);
        readTimes(FIRST_TURN);
        putInt16(m_bus.compass(), 0x03, 0);

        read();

        ASSERT_TRUE(m_backend.magneticField().has_value());
        EXPECT_NEAR(valueOf(m_backend.magneticField()).x, 100.0, NEAR);
    }

    TEST_F(Gy86BackendTest, AFailedCompassReadEmptiesTheField)
    {
        configure();
        readTimes(FIRST_TURN);
        ASSERT_TRUE(m_backend.magneticField().has_value());
        m_bus.compassPresent = false;
        readTimes(TURN_EVERY - 1);
        EXPECT_TRUE(m_backend.magneticField().has_value());
        putInt16(m_bus.mpu(), 0x43, 164);

        read(); // the next turn

        EXPECT_EQ(m_listener.results.back(), StepResult::OK);
        EXPECT_FALSE(m_backend.magneticField().has_value());
        ASSERT_TRUE(m_backend.measures().angularRate.has_value());
        EXPECT_NEAR(valueOf(m_backend.measures().angularRate).x, 0.174533, NEAR);
        EXPECT_EQ(m_backend.compassResult(), StepResult::NO_ANSWER);
    }

    TEST_F(Gy86BackendTest, AnOverflowEmptiesTheField)
    {
        configure();
        putInt16(m_bus.compass(), 0x03, -4096);

        readTimes(FIRST_TURN);

        // The compass answered: a turn, OK, with no field.
        EXPECT_TRUE(m_backend.isCompassTurn());
        EXPECT_EQ(m_backend.compassResult(), StepResult::OK);
        EXPECT_FALSE(m_backend.magneticField().has_value());
        EXPECT_TRUE(m_backend.measures().acceleration.has_value());
    }

    TEST_F(Gy86BackendTest, AFailedReadEndsTheStep)
    {
        configure();
        m_bus.mpuPresent = false;

        run(m_backend.read());

        EXPECT_EQ(m_listener.results.back(), StepResult::NO_ANSWER);
    }

    TEST_F(Gy86BackendTest, ABusyBusFailsTheFirstTransferAtOnce)
    {
        configure();
        ASSERT_EQ(m_backend.read(), StepResult::OK);
        const std::size_t ended = m_listener.results.size();

        EXPECT_EQ(m_backend.read(), StepResult::BUS_ERROR);
        EXPECT_EQ(m_listener.results.size(), ended);
    }

    TEST_F(Gy86BackendTest, ABusyBusFailsAChainedCompassReadOnly)
    {
        configure();
        readTimes(FIRST_TURN + TURN_EVERY - 1);
        ASSERT_TRUE(m_backend.magneticField().has_value());
        putInt16(m_bus.mpu(), 0x43, 164);  // angular rate X
        m_bus.busyFrom = m_bus.starts + 1; // the read of the MPU-6050 starts, its compass does not

        // The next turn: a failure of the compass, so the step ends OK, with the sample of the
        // MPU-6050.
        read();

        EXPECT_EQ(m_backend.compassResult(), StepResult::BUS_ERROR);
        EXPECT_FALSE(m_backend.magneticField().has_value());
        ASSERT_TRUE(m_backend.measures().angularRate.has_value());
        EXPECT_NEAR(valueOf(m_backend.measures().angularRate).x, 0.174533, NEAR);
    }

    TEST_F(Gy86BackendTest, ABusyBusFailsAChainedWriteOfTheConfigure)
    {
        m_bus.busyFrom = 3;

        run(m_backend.configure());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::BUS_ERROR});
    }

    TEST_F(Gy86BackendTest, AStepEndedBeforeStartReturnsIsNotLost)
    {
        configure();
        m_bus.endBeforeStartReturns = true;
        const std::size_t ended = m_listener.results.size();

        EXPECT_EQ(m_backend.probe(), StepResult::OK);
        EXPECT_EQ(m_backend.read(), StepResult::OK);

        EXPECT_EQ(m_listener.results.size(), ended + 2);
        EXPECT_EQ(m_listener.results.back(), StepResult::OK);
    }

    TEST_F(Gy86BackendTest, AFailedCompassConfigureIsNotReadAgain)
    {
        m_bus.compass()[0x0A] = 'X';
        configure();
        m_bus.starts = 0;
        const int compassStartsBefore = static_cast<int>(m_bus.writes.size());

        readTimes(FIRST_TURN);

        EXPECT_EQ(m_bus.starts, 42); // the MPU-6050 only
        EXPECT_EQ(static_cast<int>(m_bus.writes.size()), compassStartsBefore);
        EXPECT_FALSE(m_backend.magneticField().has_value());
        EXPECT_EQ(m_backend.compassResult(), StepResult::WRONG_DEVICE);
    }

    TEST_F(Gy86BackendTest, AMissingCompassIsNotReadAgain)
    {
        m_bus.compassPresent = false;
        configure();
        m_bus.compassPresent = true; // plugged later: still left alone until the next configure
        m_bus.starts = 0;

        readTimes(FIRST_TURN);

        EXPECT_EQ(m_bus.starts, 42);
        // Its turns are told all the same, with no field.
        EXPECT_TRUE(m_backend.isCompassTurn());
        EXPECT_FALSE(m_backend.magneticField().has_value());
        EXPECT_EQ(m_backend.compassResult(), StepResult::NO_ANSWER);
    }

    TEST_F(Gy86BackendTest, ACompassMissingAtAConfigureIsBackAtTheNext)
    {
        m_bus.compassPresent = false;
        configure();
        readTimes(FIRST_TURN);
        ASSERT_EQ(m_backend.compassResult(), StepResult::NO_ANSWER);
        m_bus.compassPresent = true;
        putInt16(m_bus.compass(), 0x03, 1090);

        configure();
        readTimes(FIRST_TURN);

        EXPECT_EQ(m_backend.compassResult(), StepResult::OK);
        ASSERT_TRUE(m_backend.magneticField().has_value());
        EXPECT_NEAR(valueOf(m_backend.magneticField()).x, 100.0, NEAR);
    }

    TEST_F(Gy86BackendTest, TheDataReadyIsPassedOn)
    {
        m_pin.fire();

        EXPECT_EQ(m_listener.dataReadies, 1);
    }

    TEST_F(Gy86BackendTest, AbortForgetsTheStep)
    {
        configure();
        const std::size_t ended = m_listener.results.size();
        ASSERT_EQ(m_backend.read(), StepResult::OK);

        m_backend.abort();
        m_bus.completeAll();

        EXPECT_EQ(m_bus.aborts, 1);
        EXPECT_EQ(m_listener.results.size(), ended);
    }

    TEST_F(Gy86BackendTest, APowerCycledChipIsConfiguredInFull)
    {
        configure();
        m_bus.powerCycle();
        run(m_backend.probe());
        configure();

        std::vector<RegisterWrite> twice = CONFIGURE_WRITES;
        twice.insert(twice.end(), CONFIGURE_WRITES.begin(), CONFIGURE_WRITES.end());
        EXPECT_EQ(m_bus.writes, twice);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::imu
