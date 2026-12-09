#pragma once

#include "datalink/services/abs_datalink_driver.hpp"
#include "datalink/services/abs_datalink_driver_listener.hpp"

#include <gtest/gtest.h>

namespace quadrille::datalink
{

/**
 * @brief A driver of datalink for the tests: the thread is the one of the test, which runs the
 *        work asked when it says
 * @note Its lock checks how it is used: taken again while held, which would deadlock with a
 *       real mutex, released while not held, or left held after the work, fails the test.
 */
class ManualDatalinkDriver : public AbsDatalinkDriver
{
  public:
    [[nodiscard]] StartResult start(AbsDatalinkDriverListener &listener) override
    {
        m_listener = &listener;
        return StartResult::OK;
    }

    void stop() override
    {
        m_listener = nullptr;
        m_pending = false;
    }

    void wakeUp() override
    {
        m_pending = true;
    }

    void lock() override
    {
        EXPECT_EQ(m_lockDepth, 0) << "the lock is taken again while held: a deadlock";
        ++m_lockDepth;
    }

    void unlock() override
    {
        EXPECT_EQ(m_lockDepth, 1) << "the lock is released while not held";
        --m_lockDepth;
    }

    /**
     * @brief Run the work asked by wakeUp(), once
     * @return True when work was asked, and the listener called; false when stopped
     */
    bool runPending()
    {
        if (m_listener == nullptr || !m_pending)
        {
            return false;
        }
        m_pending = false;
        m_listener->onWakeUp();
        EXPECT_EQ(m_lockDepth, 0) << "the lock is left held after the work";
        return true;
    }

    /**
     * @brief Test if work is asked
     * @return True from a wakeUp() to the next runPending()
     */
    [[nodiscard]] bool isPending() const
    {
        return m_listener != nullptr && m_pending;
    }

    /**
     * @brief Test if the lock is held
     * @return True from a lock() to its unlock()
     */
    [[nodiscard]] bool isLocked() const
    {
        return m_lockDepth > 0;
    }

  private:
    AbsDatalinkDriverListener *m_listener{nullptr};
    bool m_pending{false};
    int m_lockDepth{0};
};

} // namespace quadrille::datalink
