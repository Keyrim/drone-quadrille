#pragma once

#include "wifi/models/wifi_status.hpp"

namespace quadrille::wifi
{

/** @brief What a component that follows the Wi-Fi connection implements */
class AbsWifiListener
{
  public:
    /**
     * @brief The status of the connection changed
     * @note Called in the context that learned the change, the driver's or the time manager's:
     *       it must be short and never wait.
     * @param status The new status
     */
    virtual void onWifiChanged(const WifiStatus &status) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsWifiListener() = default;
};

} // namespace quadrille::wifi
