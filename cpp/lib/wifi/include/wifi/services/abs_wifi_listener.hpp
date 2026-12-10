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
     * @note Called in the task of WifiManager::init() for the first JOINING, and for the OFF that
     *       follows when the driver fails to start; then in the one task of the driver: it must be
     *       short and never wait.
     * @param status The new status
     */
    virtual void onWifiChanged(const WifiStatus &status) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsWifiListener() = default;
};

} // namespace quadrille::wifi
