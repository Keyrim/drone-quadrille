#pragma once

#include "imu/services/abs_imu_driver.hpp"
#include "imu/services/abs_imu_driver_listener.hpp"

namespace quadrille::imu
{

/**
 * @brief A driver of imu for the tests: the task is the thread of the test, which runs the calls
 *        asked when it says
 */
class ManualImuDriver : public AbsImuDriver
{
  public:
    [[nodiscard]] StartResult start(AbsImuDriverListener &listener) override
    {
        if (startResult == StartResult::OK)
        {
            m_listener = &listener;
        }
        return startResult;
    }

    void wakeUp() override
    {
        m_pending = true;
    }

    void wakeUpFromInterrupt() override
    {
        m_pending = true;
    }

    /** @brief Call the listener while a wake-up is pending: one asked during a call makes one more
     */
    void runPending()
    {
        while (m_listener != nullptr && m_pending)
        {
            m_pending = false;
            m_listener->onWakeUp();
        }
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns

  private:
    AbsImuDriverListener *m_listener{nullptr};
    bool m_pending{false};
};

} // namespace quadrille::imu
