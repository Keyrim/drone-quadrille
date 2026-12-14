#include "i2c/services/i2c_bus_port.hpp"
#include "i2c/services/shared_i2c_bus.hpp"

#include "fake_bus_guard.hpp"
#include "fake_i2c_bus.hpp"
#include "recording_i2c_listener.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace quadrille::i2c
{
namespace
{

    using Results = std::vector<TransferResult>;
    constexpr auto OK = TransferResult::OK;
    constexpr auto NACK = TransferResult::NACK;
    constexpr auto BUS_ERROR = TransferResult::BUS_ERROR;
    constexpr auto START_OK = AbsI2cBus::StartResult::OK;
    constexpr auto START_BUSY = AbsI2cBus::StartResult::BUSY;

    class SharedI2cBusTest : public testing::Test
    {
      protected:
        void TearDown() override
        {
            EXPECT_EQ(guard.enters(), guard.exits());
            EXPECT_FALSE(guard.held());
        }

        /** @brief A transfer to a device, to tell whose it is */
        static I2cTransfer to(std::uint8_t address)
        {
            return I2cTransfer{address, {}, {}};
        }

        /** @brief The address of the transfer started in nth place */
        [[nodiscard]] std::uint8_t addressOfStart(std::size_t nth) const
        {
            return bus.starts().at(nth).transfer.address;
        }

        static constexpr std::uint8_t A = 0x10;
        static constexpr std::uint8_t B = 0x20;
        static constexpr std::uint8_t C = 0x30;

        FakeBusGuard guard;
        FakeI2cBus bus{guard};
        SharedI2cBus shared{bus, guard};
        I2cBusPort port0{shared};
        I2cBusPort port1{shared};
        I2cBusPort port2{shared};
        RecordingI2cListener l0{guard};
        RecordingI2cListener l1{guard};
        RecordingI2cListener l2{guard};
    };

    TEST_F(SharedI2cBusTest, AFreeBusStartsATransferAtOnce)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        ASSERT_EQ(bus.starts().size(), 1U);
        bus.endTransfer(OK);
        EXPECT_EQ(l0.results(), Results{OK});
    }

    TEST_F(SharedI2cBusTest, ATransferOnATakenBusWaitsAndStartsAtTheEndOfTheOther)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        EXPECT_EQ(bus.starts().size(), 1U);
        EXPECT_TRUE(l1.results().empty());

        bus.endTransfer(OK);
        EXPECT_EQ(l0.results(), Results{OK});
        ASSERT_EQ(bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
        EXPECT_TRUE(l1.results().empty());

        bus.endTransfer(NACK);
        EXPECT_EQ(l1.results(), Results{NACK});
    }

    TEST_F(SharedI2cBusTest, ASecondTransferOfAPortIsBusy)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port0.start(to(A), l0), START_BUSY);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_BUSY);
        EXPECT_EQ(bus.starts().size(), 1U);
    }

    TEST_F(SharedI2cBusTest, AChainedTransferGoesBeforeOneThatWaits)
    {
        l0.chain = RecordingI2cListener::Chain{&port0, to(C)};
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);

        bus.endTransfer(OK);
        ASSERT_EQ(bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), C);

        bus.endTransfer(OK);
        ASSERT_EQ(bus.starts().size(), 3U);
        EXPECT_EQ(addressOfStart(2), B);
    }

    TEST_F(SharedI2cBusTest, TheFirstPortMadeGoesFirst)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port2.start(to(C), l2), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);

        bus.endTransfer(OK);
        ASSERT_EQ(bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
        bus.endTransfer(OK);
        ASSERT_EQ(bus.starts().size(), 3U);
        EXPECT_EQ(addressOfStart(2), C);
    }

    TEST_F(SharedI2cBusTest, AbortDropsATransferThatWaits)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        port1.abort();

        bus.endTransfer(OK);
        EXPECT_EQ(bus.starts().size(), 1U);
        EXPECT_TRUE(l1.results().empty());
        EXPECT_EQ(bus.aborts(), 0U);
    }

    TEST_F(SharedI2cBusTest, AbortEndsATransferThatRuns)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        port0.abort();
        EXPECT_EQ(bus.aborts(), 1U);

        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        EXPECT_EQ(bus.starts().size(), 2U);
    }

    TEST_F(SharedI2cBusTest, AnEndDuringAnAbortIsDropped)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        bus.endDuringAbort = OK;

        port0.abort();
        EXPECT_TRUE(l0.results().empty());
        ASSERT_EQ(bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
    }

    TEST_F(SharedI2cBusTest, AbortNeverTouchesTheTransferOfAnotherPort)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        port1.abort();
        EXPECT_EQ(bus.aborts(), 0U);

        bus.endTransfer(OK);
        EXPECT_EQ(l0.results(), Results{OK});
    }

    TEST_F(SharedI2cBusTest, RecoverOnAFreeBusRecovers)
    {
        EXPECT_EQ(port0.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(bus.recovers(), 1U);

        bus.recoverResult = AbsI2cBus::RecoverResult::STUCK;
        EXPECT_EQ(port0.recover(), AbsI2cBus::RecoverResult::STUCK);
        EXPECT_EQ(bus.recovers(), 2U);
    }

    TEST_F(SharedI2cBusTest, RecoverWhileAnotherPortRunsDoesNothing)
    {
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        EXPECT_EQ(port0.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(bus.recovers(), 0U);

        bus.endTransfer(OK);
        EXPECT_EQ(l1.results(), Results{OK});
    }

    TEST_F(SharedI2cBusTest, RecoverEndsItsOwnTransferFirst)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port0.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(bus.aborts(), 1U);
        EXPECT_EQ(bus.recovers(), 1U);
        EXPECT_TRUE(l0.results().empty());
    }

    TEST_F(SharedI2cBusTest, ATransferStartedDuringARecoveryWaits)
    {
        bus.duringRecover = [this]
        {
            EXPECT_EQ(port1.start(to(B), l1), START_OK);
            EXPECT_TRUE(bus.starts().empty());
        };
        EXPECT_EQ(port0.recover(), AbsI2cBus::RecoverResult::OK);

        ASSERT_EQ(bus.starts().size(), 1U);
        EXPECT_EQ(addressOfStart(0), B);
    }

    TEST_F(SharedI2cBusTest, ARefusedStartEndsTheWaitingTransferWithABusError)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        bus.refuseNextStart = true;

        bus.endTransfer(OK);
        EXPECT_EQ(l0.results(), Results{OK});
        EXPECT_EQ(l1.results(), Results{BUS_ERROR});
        // The bus is free: a transfer starts at once.
        EXPECT_EQ(port0.start(to(C), l0), START_OK);
        EXPECT_EQ(bus.starts().size(), 2U);
    }

    TEST_F(SharedI2cBusTest, ARefusedStartOnAFreeBusIsBusyAndLeavesItFree)
    {
        bus.refuseNextStart = true;
        EXPECT_EQ(port0.start(to(A), l0), START_BUSY);
        EXPECT_TRUE(bus.starts().empty());
        EXPECT_TRUE(l0.results().empty());

        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(bus.starts().size(), 1U);
    }

    TEST_F(SharedI2cBusTest, AfterARefusalTheNextWaitingPortStarts)
    {
        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        EXPECT_EQ(port2.start(to(C), l2), START_OK);
        bus.refuseNextStart = true;

        bus.endTransfer(OK);
        EXPECT_EQ(l1.results(), Results{BUS_ERROR});
        ASSERT_EQ(bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), C);
        EXPECT_TRUE(l2.results().empty());
    }

    TEST_F(SharedI2cBusTest, TheBusIsStartedInsideTheCriticalSection)
    {
        // What closes the window between the hold of the bus and its start, in which the abort of
        // the same port would come: the abort of the port that waits runs in the interrupts and
        // tasks the section holds off.
        std::vector<bool> held;
        bus.duringStart = [&held](bool inside) { held.push_back(inside); };

        EXPECT_EQ(port0.start(to(A), l0), START_OK);
        EXPECT_EQ(port1.start(to(B), l1), START_OK);
        bus.endTransfer(OK); // the start of port 1 from the end of port 0
        port1.abort();
        EXPECT_EQ(bus.aborts(), 1U);
        EXPECT_TRUE(l1.results().empty());

        EXPECT_EQ(held, (std::vector<bool>{true, true}));
    }

    TEST_F(SharedI2cBusTest, APortPastTheMaximumIsAlwaysBusy)
    {
        I2cBusPort port3{shared};
        I2cBusPort port4{shared};
        EXPECT_EQ(port3.start(to(A), l0), START_OK);
        EXPECT_EQ(port4.start(to(B), l1), START_BUSY);
        EXPECT_EQ(port4.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(bus.recovers(), 0U);
        port4.abort();
        EXPECT_EQ(bus.aborts(), 0U);
        bus.endTransfer(OK);
        EXPECT_EQ(l0.results(), Results{OK});
    }

} // namespace
} // namespace quadrille::i2c
