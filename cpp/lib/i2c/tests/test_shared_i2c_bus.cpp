#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/i2c_bus_port.hpp"
#include "i2c/services/shared_i2c_bus.hpp"
#include "i2c/types/transfer_result.hpp"

#include "fake_i2c_bus.hpp"
#include "recording_i2c_listener.hpp"
#include "section_check.hpp"

#include <act_os/critical_section.hpp>

#include <gtest/gtest.h>

#include <cstddef>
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
            // Every path gave the section back: the Linux port asserts on one still held.
            checkFree(m_guard);
        }

        /** @brief A transfer to a device, to tell whose it is */
        static I2cTransfer To(std::uint8_t address)
        {
            return I2cTransfer{.address = address, .write = {}, .read = {}};
        }

        /** @brief The address of the transfer started in nth place */
        [[nodiscard]] std::uint8_t addressOfStart(std::size_t nth) const
        {
            return m_bus.starts().at(nth).transfer.address;
        }

        static constexpr std::uint8_t A = 0x10;
        static constexpr std::uint8_t B = 0x20;
        static constexpr std::uint8_t C = 0x30;

        act::os::CriticalSection m_guard;
        FakeI2cBus m_bus{m_guard};
        SharedI2cBus m_shared{m_bus, m_guard};
        I2cBusPort m_port0{m_shared};
        I2cBusPort m_port1{m_shared};
        I2cBusPort m_port2{m_shared};
        RecordingI2cListener m_l0{m_guard};
        RecordingI2cListener m_l1{m_guard};
        RecordingI2cListener m_l2{m_guard};
    };

    TEST_F(SharedI2cBusTest, AFreeBusStartsATransferAtOnce)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        ASSERT_EQ(m_bus.starts().size(), 1U);
        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l0.results(), Results{OK});
    }

    TEST_F(SharedI2cBusTest, ATransferOnATakenBusWaitsAndStartsAtTheEndOfTheOther)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        EXPECT_EQ(m_bus.starts().size(), 1U);
        EXPECT_TRUE(m_l1.results().empty());

        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l0.results(), Results{OK});
        ASSERT_EQ(m_bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
        EXPECT_TRUE(m_l1.results().empty());

        m_bus.endTransfer(NACK);
        EXPECT_EQ(m_l1.results(), Results{NACK});
    }

    TEST_F(SharedI2cBusTest, ASecondTransferOfAPortIsBusy)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_BUSY);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_BUSY);
        EXPECT_EQ(m_bus.starts().size(), 1U);
    }

    TEST_F(SharedI2cBusTest, AChainedTransferGoesBeforeOneThatWaits)
    {
        m_l0.chain = RecordingI2cListener::Chain{.bus = &m_port0, .transfer = To(C)};
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);

        m_bus.endTransfer(OK);
        ASSERT_EQ(m_bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), C);

        m_bus.endTransfer(OK);
        ASSERT_EQ(m_bus.starts().size(), 3U);
        EXPECT_EQ(addressOfStart(2), B);
    }

    TEST_F(SharedI2cBusTest, TheFirstPortMadeGoesFirst)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port2.start(To(C), m_l2), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);

        m_bus.endTransfer(OK);
        ASSERT_EQ(m_bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
        m_bus.endTransfer(OK);
        ASSERT_EQ(m_bus.starts().size(), 3U);
        EXPECT_EQ(addressOfStart(2), C);
    }

    TEST_F(SharedI2cBusTest, AbortDropsATransferThatWaits)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        m_port1.abort();

        m_bus.endTransfer(OK);
        EXPECT_EQ(m_bus.starts().size(), 1U);
        EXPECT_TRUE(m_l1.results().empty());
        EXPECT_EQ(m_bus.aborts(), 0U);
    }

    TEST_F(SharedI2cBusTest, AbortEndsATransferThatRuns)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        m_port0.abort();
        EXPECT_EQ(m_bus.aborts(), 1U);

        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        EXPECT_EQ(m_bus.starts().size(), 2U);
    }

    TEST_F(SharedI2cBusTest, AnEndDuringAnAbortIsDropped)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        m_bus.endDuringAbort = OK;

        m_port0.abort();
        EXPECT_TRUE(m_l0.results().empty());
        ASSERT_EQ(m_bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
    }

    TEST_F(SharedI2cBusTest, AbortNeverTouchesTheTransferOfAnotherPort)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        m_port1.abort();
        EXPECT_EQ(m_bus.aborts(), 0U);

        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l0.results(), Results{OK});
    }

    TEST_F(SharedI2cBusTest, RecoverOnAFreeBusRecovers)
    {
        EXPECT_EQ(m_port0.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(m_bus.recovers(), 1U);

        m_bus.recoverResult = AbsI2cBus::RecoverResult::STUCK;
        EXPECT_EQ(m_port0.recover(), AbsI2cBus::RecoverResult::STUCK);
        EXPECT_EQ(m_bus.recovers(), 2U);
    }

    TEST_F(SharedI2cBusTest, RecoverWhileAnotherPortRunsDoesNothing)
    {
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        EXPECT_EQ(m_port0.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(m_bus.recovers(), 0U);

        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l1.results(), Results{OK});
    }

    TEST_F(SharedI2cBusTest, RecoverEndsItsOwnTransferFirst)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port0.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(m_bus.aborts(), 1U);
        EXPECT_EQ(m_bus.recovers(), 1U);
        EXPECT_TRUE(m_l0.results().empty());
    }

    TEST_F(SharedI2cBusTest, ATransferStartedDuringARecoveryWaits)
    {
        m_bus.duringRecover = [this] {
            EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
            EXPECT_TRUE(m_bus.starts().empty());
        };
        EXPECT_EQ(m_port0.recover(), AbsI2cBus::RecoverResult::OK);

        ASSERT_EQ(m_bus.starts().size(), 1U);
        EXPECT_EQ(addressOfStart(0), B);
    }

    TEST_F(SharedI2cBusTest, ARefusedStartEndsTheWaitingTransferWithABusError)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        m_bus.refuseNextStart = true;

        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l0.results(), Results{OK});
        EXPECT_EQ(m_l1.results(), Results{BUS_ERROR});
        // The bus is free: a transfer starts at once.
        EXPECT_EQ(m_port0.start(To(C), m_l0), START_OK);
        EXPECT_EQ(m_bus.starts().size(), 2U);
    }

    TEST_F(SharedI2cBusTest, ARefusedStartOnAFreeBusIsBusyAndLeavesItFree)
    {
        m_bus.refuseNextStart = true;
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_BUSY);
        EXPECT_TRUE(m_bus.starts().empty());
        EXPECT_TRUE(m_l0.results().empty());

        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_bus.starts().size(), 1U);
    }

    TEST_F(SharedI2cBusTest, AfterARefusalTheNextWaitingPortStarts)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        EXPECT_EQ(m_port2.start(To(C), m_l2), START_OK);
        m_bus.refuseNextStart = true;

        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l1.results(), Results{BUS_ERROR});
        ASSERT_EQ(m_bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), C);
        EXPECT_TRUE(m_l2.results().empty());
    }

    TEST_F(SharedI2cBusTest, TheSectionOfTheBusNestsInsideTheOneOfTheArbiter)
    {
        // The fake bus takes a section of its own in start(), as I2c1Bus does, inside the one of
        // the arbiter: two sections, one inside the other, which the Linux port allows; it
        // asserts on one section taken twice.
        std::size_t inside = 0;
        m_bus.duringStart = [&inside] { ++inside; };

        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        m_bus.endTransfer(OK); // the start of port 1 from the end of port 0
        EXPECT_EQ(inside, 2U);
        ASSERT_EQ(m_bus.starts().size(), 2U);
        EXPECT_EQ(addressOfStart(1), B);
    }

    /** @brief The cases that stop the test program, run apart by GoogleTest */
    using SharedI2cBusDeathTest = SharedI2cBusTest;

    // What closes the window between the hold of the bus and its start, in which the abort of the
    // same port would come: the abort of the port that waits runs in the interrupts and tasks the
    // section holds off. Taking the section in the start of the bus shows it held there: the Linux
    // port asserts when a thread takes a section it holds.

    // NOLINTBEGIN(readability-function-cognitive-complexity): only from EXPECT_DEATH
    TEST_F(SharedI2cBusDeathTest, TheBusIsStartedInsideTheCriticalSection)
    {
        m_bus.duringStart = [this] { checkFree(m_guard); };
        EXPECT_DEATH(static_cast<void>(m_port0.start(To(A), m_l0)), "taken twice");
    }

    TEST_F(SharedI2cBusDeathTest, AWaitingTransferIsStartedInsideTheCriticalSection)
    {
        EXPECT_EQ(m_port0.start(To(A), m_l0), START_OK);
        EXPECT_EQ(m_port1.start(To(B), m_l1), START_OK);
        m_bus.duringStart = [this] { checkFree(m_guard); };
        EXPECT_DEATH(m_bus.endTransfer(OK), "taken twice");
    }
    // NOLINTEND(readability-function-cognitive-complexity)

    TEST_F(SharedI2cBusTest, APortPastTheMaximumIsAlwaysBusy)
    {
        I2cBusPort port3{m_shared};
        I2cBusPort port4{m_shared};
        EXPECT_EQ(port3.start(To(A), m_l0), START_OK);
        EXPECT_EQ(port4.start(To(B), m_l1), START_BUSY);
        EXPECT_EQ(port4.recover(), AbsI2cBus::RecoverResult::OK);
        EXPECT_EQ(m_bus.recovers(), 0U);
        port4.abort();
        EXPECT_EQ(m_bus.aborts(), 0U);
        m_bus.endTransfer(OK);
        EXPECT_EQ(m_l0.results(), Results{OK});
    }

} // namespace
} // namespace quadrille::i2c
