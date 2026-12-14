#pragma once

#include "fake_bus_guard.hpp"
#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

namespace quadrille::i2c
{

/**
 * @brief A bus for the tests: records what starts, and lets the test tell the ends, as the
 *        interrupt of the bus would, in the thread of the test
 * @note Every call asserts that the critical section of the guard is not held.
 */
class FakeI2cBus : public AbsI2cBus
{
  public:
    /** @brief A transfer started, and who is told its end */
    struct Started
    {
        I2cTransfer transfer;
        AbsI2cListener *listener;
    };

  public:
    explicit FakeI2cBus(const FakeBusGuard &guard)
        : m_guard(guard)
    {
    }

    [[nodiscard]] StartResult start(const I2cTransfer &transfer, AbsI2cListener &listener) override
    {
        // The arbiter starts the bus inside its critical section.
        if (duringStart)
        {
            duringStart(m_guard.held());
        }
        if (refuseNextStart)
        {
            refuseNextStart = false;
            return StartResult::BUSY;
        }
        m_starts.push_back({transfer, &listener});
        return StartResult::OK;
    }

    void abort() override
    {
        EXPECT_FALSE(m_guard.held());
        ++m_aborts;
        if (endDuringAbort)
        {
            const TransferResult result = *endDuringAbort;
            endDuringAbort.reset();
            endTransfer(result);
        }
    }

    [[nodiscard]] RecoverResult recover() override
    {
        EXPECT_FALSE(m_guard.held());
        ++m_recovers;
        if (duringRecover)
        {
            duringRecover();
        }
        return recoverResult;
    }

    /** @brief Tell the end of the last transfer started to its listener */
    void endTransfer(TransferResult result)
    {
        EXPECT_FALSE(m_guard.held());
        ASSERT_FALSE(m_starts.empty());
        m_starts.back().listener->onTransferDone(result);
    }

    /** @brief The transfers started, in order */
    [[nodiscard]] const std::vector<Started> &starts() const
    {
        return m_starts;
    }

    /** @brief The calls of abort() */
    [[nodiscard]] std::size_t aborts() const
    {
        return m_aborts;
    }

    /** @brief The calls of recover() */
    [[nodiscard]] std::size_t recovers() const
    {
        return m_recovers;
    }

  public:
    /** @brief The next start() answers BUSY, once */
    bool refuseNextStart{false};

    /** @brief An end told from within abort(), as an interrupt that came during it */
    std::optional<TransferResult> endDuringAbort;

    /** @brief Run at the head of start(), told whether the guard is held */
    std::function<void(bool)> duringStart;

    /** @brief Run from within recover() */
    std::function<void()> duringRecover;

    /** @brief What recover() answers */
    RecoverResult recoverResult{RecoverResult::OK};

  private:
    const FakeBusGuard &m_guard;
    std::vector<Started> m_starts;
    std::size_t m_aborts{0};
    std::size_t m_recovers{0};
};

} // namespace quadrille::i2c
