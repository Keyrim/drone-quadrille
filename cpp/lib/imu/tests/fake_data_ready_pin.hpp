#pragma once

#include "imu/services/abs_data_ready_listener.hpp"
#include "imu/services/abs_data_ready_pin.hpp"

namespace quadrille::imu
{

/** @brief A data ready pin for the tests: the test fires it, as its interrupt would */
class FakeDataReadyPin : public AbsDataReadyPin
{
  public:
    [[nodiscard]] StartResult start(AbsDataReadyListener &listener) override
    {
        ++starts;
        m_listener = &listener;
        return startResult;
    }

    /** @brief Tell a data ready, as its interrupt would */
    void fire()
    {
        m_listener->onDataReady();
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    int starts{0};                            ///< How many times start() was called

  private:
    AbsDataReadyListener *m_listener{nullptr};
};

} // namespace quadrille::imu
