#pragma once

#include <cstdint>

namespace quadrille::wifi
{

/**
 * @brief What a Wi-Fi driver tells its manager
 * @note The driver calls every method from one task only, the same for every call, and none once
 *       its start() returned FAILED: the listener may then write its state with no lock.
 */
class AbsWifiDriverListener
{
  public:
    /**
     * @brief The node got an address on the network
     * @note Called from the task of the driver.
     * @param ipv4 The address of the node, in host order
     * @param rssi The signal of the access point, in dBm
     * @param channel The channel of the network
     */
    virtual void onConnected(std::uint32_t ipv4, std::int8_t rssi, std::uint8_t channel) = 0;

    /**
     * @brief The node is not associated: a join failed, or the network was lost
     * @note Called from the task of the driver.
     * @param reason The reason the chip gives, or the driver for a join refused before the chip
     *        tried it, kept as a number
     */
    virtual void onDisconnected(std::uint16_t reason) = 0;

    /**
     * @brief The node lost its address while it is still associated
     * @note Called from the task of the driver. The driver gets an address again, or
     *       disconnects.
     */
    virtual void onAddressLost() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsWifiDriverListener() = default;
};

} // namespace quadrille::wifi
