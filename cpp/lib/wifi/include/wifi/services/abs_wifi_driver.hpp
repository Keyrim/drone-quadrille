#pragma once

#include "wifi/models/wifi_config.hpp"

#include <cstdint>

namespace quadrille::wifi
{

class AbsWifiDriverListener;

/**
 * @brief The Wi-Fi of a node: its chip, behind WifiManager
 * @note One implementation per node, each in its own target: the program links the one it needs
 *       (rules/coding-rules/cpp.md, CPP-10).
 * @note A driver calls its listener from one task only, the same for every call, and never once
 *       its start() returned FAILED: WifiManager writes its status from these calls, with no lock,
 *       and has one writer only.
 */
class AbsWifiDriver
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,     ///< The Wi-Fi of the chip runs: join() can be called
        FAILED, ///< The Wi-Fi of the chip did not start
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsWifiDriver() = default;

  public:
    /**
     * @brief Start the Wi-Fi of the chip, as a station; called once, before the first join()
     * @param listener Told what happens to the connection, from one task of the driver; never
     *        called when the start fails; must outlive the driver
     * @return OK if the Wi-Fi runs, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsWifiDriverListener &listener) = 0;

    /**
     * @brief Join a network
     * @note Never waits: the outcome is told to the listener, as an address (onConnected()) or a
     *       disconnection (onDisconnected()), from the task of the driver, a join refused at once
     *       included. Callable from any task or thread, never from an interrupt.
     * @param config The network
     */
    virtual void join(const WifiConfig &config) = 0;
};

} // namespace quadrille::wifi
