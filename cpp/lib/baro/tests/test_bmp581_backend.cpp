#include "fake_bmp581_bus.hpp"

#include "baro/models/baro_measures.hpp"
#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/services/bmp581_backend.hpp"
#include "baro/types/step_result.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/types/transfer_result.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace quadrille::baro
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the registers
    // and the values of the datasheet are the point of these tests; they are written as they are.

    /** @brief A listener that keeps the step results */
    class StepListener final : public AbsBaroBackendListener
    {
      public:
        void onStepDone(StepResult result) override
        {
            results.push_back(result);
        }

        std::vector<StepResult> results;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class Bmp581BackendTest : public ::testing::Test
    {
      protected:
        Bmp581BackendTest()
        {
            m_backend.start(m_listener);
        }

        /** @brief Run a step to its end, expecting it to start */
        void run(StepResult started)
        {
            ASSERT_EQ(started, StepResult::OK);
            m_bus.completeAll();
        }

        /** @brief Run a probe, expecting it to end OK */
        void probe()
        {
            run(m_backend.probe());
            ASSERT_EQ(m_listener.results.back(), StepResult::OK);
        }

        /** @brief Run a read, expecting it to end OK */
        void read()
        {
            run(m_backend.read());
            ASSERT_EQ(m_listener.results.back(), StepResult::OK);
        }

        FakeBmp581Bus m_bus;
        StepListener m_listener;
        Bmp581Backend m_backend{m_bus};
    };

    TEST_F(Bmp581BackendTest, ProbeRecoversTheBusFirst)
    {
        run(m_backend.probe());

        EXPECT_EQ(m_bus.recovers, 1);
        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::OK});
    }

    TEST_F(Bmp581BackendTest, AStuckBusFailsTheProbe)
    {
        m_bus.recoverResult = i2c::AbsI2cBus::RecoverResult::STUCK;

        EXPECT_EQ(m_backend.probe(), StepResult::BUS_STUCK);

        EXPECT_EQ(m_bus.starts, 0);
        EXPECT_TRUE(m_listener.results.empty());
    }

    TEST_F(Bmp581BackendTest, ProbeFindsTheChipAt0x47)
    {
        probe();

        EXPECT_EQ(m_backend.address(), std::optional<std::uint8_t>(0x47));
    }

    TEST_F(Bmp581BackendTest, ProbeFallsBackTo0x46)
    {
        m_bus.chipAddress = 0x46;

        probe();

        EXPECT_EQ(m_backend.address(), std::optional<std::uint8_t>(0x46));
    }

    TEST_F(Bmp581BackendTest, ASilentChipIsNoAnswer)
    {
        m_bus.chipAddress.reset();

        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::NO_ANSWER});
        EXPECT_FALSE(m_backend.address().has_value());
        EXPECT_EQ(m_bus.addressesTried, (std::vector<std::uint8_t>{0x47, 0x46}));
    }

    TEST_F(Bmp581BackendTest, BothChipIdsOfTheFamilyAreAccepted)
    {
        m_bus.chipId = 0x50;
        probe();
        m_bus.chipId = 0x51;
        probe();

        EXPECT_EQ(m_listener.results, (std::vector<StepResult>{StepResult::OK, StepResult::OK}));
    }

    TEST_F(Bmp581BackendTest, AWrongChipIsAWrongDevice)
    {
        m_bus.chipId = 0x60;

        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::WRONG_DEVICE});
        EXPECT_FALSE(m_backend.address().has_value());
    }

    TEST_F(Bmp581BackendTest, AChipNotReadyIsNotReady)
    {
        m_bus.status = 0x00; // NVM not ready
        run(m_backend.probe());
        m_bus.status = 0x06; // NVM ready, but in error
        run(m_backend.probe());

        EXPECT_EQ(m_listener.results,
                  (std::vector<StepResult>{StepResult::NOT_READY, StepResult::NOT_READY}));
        EXPECT_FALSE(m_backend.address().has_value());
    }

    TEST_F(Bmp581BackendTest, AChipNotReadyIsResetAtItsAddress)
    {
        m_bus.status = 0x01; // As read on the bench, the chip just powered: NVM not ready

        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::NOT_READY});
        EXPECT_EQ(m_bus.writes, (std::vector<RegisterWrite>{{0x47, 0x7E, 0xB6}}));
        EXPECT_FALSE(m_backend.address().has_value());
    }

    TEST_F(Bmp581BackendTest, TheProbeAfterAResetFindsTheChip)
    {
        m_bus.status = 0x01;
        run(m_backend.probe());

        probe();

        EXPECT_EQ(m_backend.address(), std::optional<std::uint8_t>(0x47));
        EXPECT_EQ(m_bus.writes.size(), 1U); // The chip ready: no second reset
    }

    TEST_F(Bmp581BackendTest, AChipReadyIsNotReset)
    {
        probe();

        EXPECT_TRUE(m_bus.writes.empty());
    }

    TEST_F(Bmp581BackendTest, ARefusedResetIsABusError)
    {
        m_bus.status = 0x01;
        m_bus.busyFrom = 2; // CHIP_ID and STATUS start, the reset does not

        run(m_backend.probe());

        EXPECT_EQ(m_listener.results, std::vector<StepResult>{StepResult::BUS_ERROR});
        EXPECT_TRUE(m_bus.writes.empty());
    }

    TEST_F(Bmp581BackendTest, ConfigureWritesEveryRegisterInOrder)
    {
        probe();

        run(m_backend.configure());

        EXPECT_EQ(m_listener.results.back(), StepResult::OK);
        EXPECT_EQ(m_bus.writes,
                  (std::vector<RegisterWrite>{{0x47, 0x37, 0x80},
                                              {0x47, 0x31, 0x00},
                                              {0x47, 0x36, 0x72},
                                              {0x47, 0x37, 0xBD}}));
    }

    TEST_F(Bmp581BackendTest, ConfigureWritesAt0x46WhenTheProbeFoundItThere)
    {
        m_bus.chipAddress = 0x46;
        probe();

        run(m_backend.configure());

        EXPECT_EQ(m_bus.writes,
                  (std::vector<RegisterWrite>{{0x46, 0x37, 0x80},
                                              {0x46, 0x31, 0x00},
                                              {0x46, 0x36, 0x72},
                                              {0x46, 0x37, 0xBD}}));
    }

    TEST_F(Bmp581BackendTest, APowerCycledChipIsConfiguredInFull)
    {
        probe();
        run(m_backend.configure());
        run(m_backend.configure());

        EXPECT_EQ(m_bus.writes.size(), 8U);
        EXPECT_EQ(m_bus.writes[4], (RegisterWrite{0x47, 0x37, 0x80}));
        EXPECT_EQ(m_bus.writes[7], (RegisterWrite{0x47, 0x37, 0xBD}));
    }

    TEST_F(Bmp581BackendTest, AReadConvertsToPascalsAndDegrees)
    {
        probe();
        m_bus.data = {0x00, 0x00, 0x19, 0x40, 0xF3, 0x62};
        read();
        ASSERT_TRUE(m_backend.measures().temperature.has_value());
        ASSERT_TRUE(m_backend.measures().pressure.has_value());
        EXPECT_FLOAT_EQ(m_backend.measures().temperature.value_or(0.0F), 25.0F);
        EXPECT_FLOAT_EQ(m_backend.measures().pressure.value_or(0.0F), 101325.0F);

        m_bus.data = {0x00, 0x80, 0xF5, 0x10, 0xA8, 0x61};
        read();

        EXPECT_FLOAT_EQ(m_backend.measures().temperature.value_or(0.0F), -10.5F);
        EXPECT_FLOAT_EQ(m_backend.measures().pressure.value_or(0.0F), 100000.25F);
    }

    TEST_F(Bmp581BackendTest, AReadOfTheResetValueHoldsNoData)
    {
        probe();
        m_bus.data = {0x00, 0x00, 0x19, 0x40, 0xF3, 0x62};
        read();

        m_bus.data = {0x7F, 0x7F, 0x7F, 0x40, 0xF3, 0x62}; // the temperature
        run(m_backend.read());
        EXPECT_EQ(m_listener.results.back(), StepResult::NO_DATA);
        m_bus.data = {0x00, 0x00, 0x19, 0x7F, 0x7F, 0x7F}; // the pressure
        run(m_backend.read());
        EXPECT_EQ(m_listener.results.back(), StepResult::NO_DATA);

        EXPECT_FLOAT_EQ(m_backend.measures().temperature.value_or(0.0F), 25.0F);
        EXPECT_FLOAT_EQ(m_backend.measures().pressure.value_or(0.0F), 101325.0F);
    }

    TEST_F(Bmp581BackendTest, MeasuresAreEmptyBeforeTheFirstRead)
    {
        const BaroMeasures measures = m_backend.measures();

        EXPECT_FALSE(measures.pressure.has_value());
        EXPECT_FALSE(measures.temperature.has_value());
    }

    TEST_F(Bmp581BackendTest, ANackDuringAReadIsNoAnswer)
    {
        probe();
        m_bus.failNext = i2c::TransferResult::NACK;

        run(m_backend.read());

        EXPECT_EQ(m_listener.results.back(), StepResult::NO_ANSWER);
        EXPECT_FALSE(m_backend.measures().pressure.has_value());
    }

    TEST_F(Bmp581BackendTest, ABusErrorFailsTheStep)
    {
        probe();
        m_bus.failNext = i2c::TransferResult::BUS_ERROR;

        run(m_backend.read());

        EXPECT_EQ(m_listener.results.back(), StepResult::BUS_ERROR);
    }

    TEST_F(Bmp581BackendTest, ARefusedStartFailsTheStep)
    {
        probe();
        const std::size_t ended = m_listener.results.size();
        m_bus.busyFrom = m_bus.starts;

        EXPECT_EQ(m_backend.read(), StepResult::BUS_ERROR);
        EXPECT_EQ(m_backend.configure(), StepResult::BUS_ERROR);
        EXPECT_EQ(m_backend.probe(), StepResult::BUS_ERROR);

        EXPECT_EQ(m_listener.results.size(), ended);
    }

    TEST_F(Bmp581BackendTest, ARefusedChainedStartEndsTheStep)
    {
        probe();
        m_bus.busyFrom = m_bus.starts + 2;

        run(m_backend.configure());

        EXPECT_EQ(m_listener.results.back(), StepResult::BUS_ERROR);
        EXPECT_EQ(m_bus.writes.size(), 2U);
    }

    TEST_F(Bmp581BackendTest, AbortStopsTheStep)
    {
        probe();
        const std::size_t ended = m_listener.results.size();
        ASSERT_EQ(m_backend.read(), StepResult::OK);

        m_backend.abort();
        m_bus.completeAll();

        EXPECT_EQ(m_bus.aborts, 1);
        EXPECT_EQ(m_listener.results.size(), ended);
    }

    TEST_F(Bmp581BackendTest, AnEndBeforeStartReturnsIsTaken)
    {
        m_bus.endBeforeStartReturns = true;
        m_bus.data = {0x00, 0x00, 0x19, 0x40, 0xF3, 0x62};

        EXPECT_EQ(m_backend.probe(), StepResult::OK);
        EXPECT_EQ(m_backend.configure(), StepResult::OK);
        EXPECT_EQ(m_backend.read(), StepResult::OK);

        EXPECT_EQ(m_listener.results,
                  (std::vector<StepResult>{StepResult::OK, StepResult::OK, StepResult::OK}));
        EXPECT_EQ(m_backend.address(), std::optional<std::uint8_t>(0x47));
        EXPECT_EQ(m_bus.writes.size(), 4U);
        EXPECT_FLOAT_EQ(m_backend.measures().pressure.value_or(0.0F), 101325.0F);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::baro
