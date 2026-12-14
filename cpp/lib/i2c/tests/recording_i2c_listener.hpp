#pragma once

#include "fake_bus_guard.hpp"
#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <gtest/gtest.h>

#include <optional>
#include <vector>

namespace quadrille::i2c
{

/** @brief A listener for the tests: records each result; may start a transfer at its first end */
class RecordingI2cListener final : public AbsI2cListener
{
  public:
    /** @brief A transfer to start at the first end, and on which bus */
    struct Chain
    {
        AbsI2cBus *bus;
        I2cTransfer transfer;
    };

  public:
    explicit RecordingI2cListener(const FakeBusGuard &guard)
        : m_guard(guard)
    {
    }

    void onTransferDone(TransferResult result) override
    {
        EXPECT_FALSE(m_guard.held());
        m_results.push_back(result);
        if (chain)
        {
            const Chain next = *chain;
            chain.reset();
            EXPECT_EQ(next.bus->start(next.transfer, *this), AbsI2cBus::StartResult::OK);
        }
    }

    /** @brief The results told so far, in order */
    [[nodiscard]] const std::vector<TransferResult> &results() const
    {
        return m_results;
    }

  public:
    /** @brief Started, once, at the first end */
    std::optional<Chain> chain;

  private:
    const FakeBusGuard &m_guard;
    std::vector<TransferResult> m_results;
};

} // namespace quadrille::i2c
