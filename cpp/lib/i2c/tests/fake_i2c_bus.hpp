#pragma once

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"
#include "section_check.hpp"

#include <act_os/critical_section.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <functional>
#include <mutex>
#include <optional>
#include <vector>

namespace quadrille::i2c
{

/**
 * @brief A bus for the tests: records what starts, and lets the test tell the ends, as the
 *        interrupt of the bus would, in the thread of the test
 * @note abort(), recover() and the ends check that the critical section of the arbiter is free,
 *       by taking it. start() takes a section of its own, inside the one of the arbiter, as
 *       I2c1Bus::start() does.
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
    /** @param guard The critical section of the arbiter */
    explicit FakeI2cBus(act::os::CriticalSection &guard)
        : m_guard(guard)
    {
    }

    [[nodiscard]] StartResult start(const I2cTransfer &transfer, AbsI2cListener &listener) override
    {
        // The arbiter starts the bus inside its critical section; this one is taken inside it.
        const std::lock_guard lock{m_section};
        if (duringStart)
        {
            duringStart();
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
        checkFree(m_guard);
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
        checkFree(m_guard);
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
        checkFree(m_guard);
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

    /** @brief Run in start(), inside both sections */
    std::function<void()> duringStart;

    /** @brief Run from within recover() */
    std::function<void()> duringRecover;

    /** @brief What recover() answers */
    RecoverResult recoverResult{RecoverResult::OK};

  private:
    act::os::CriticalSection &m_guard;
    /** @brief The section of the bus itself, as the one of I2c1Bus */
    act::os::CriticalSection m_section;
    std::vector<Started> m_starts;
    std::size_t m_aborts{0};
    std::size_t m_recovers{0};
};

} // namespace quadrille::i2c
