#pragma once

#include "sim/services/step_channel.hpp"

#include <cstdint>
#include <memory>

namespace quadrille::sim
{

/**
 * @brief How the two ends of the link of a step find each other: listen() and accept() for the end
 *        of Gazebo, connect() for the drone
 */
class AbsStepTransport
{
  public:
    /** @brief What became of a listen() */
    enum class ListenResult : std::uint8_t
    {
        OK,    ///< The drones can connect
        TAKEN, ///< Another listener holds the place
        FAILED ///< The system refused the socket; errno says why
    };

    /** @brief What became of a connect() */
    enum class ConnectResult : std::uint8_t
    {
        OK,        ///< The channel is made
        NO_GAZEBO, ///< No one listens, or the listener takes no more drones
        FAILED     ///< The system refused the socket
    };

    virtual ~AbsStepTransport() = default;

    /**
     * @brief Take the place where the drones connect, held until the transport is destroyed
     * @return OK when the drones can connect
     */
    [[nodiscard]] virtual ListenResult listen() = 0;

    /**
     * @brief Take a drone that connects, without waiting
     * @return Its channel, or null when none connects, or before listen()
     */
    [[nodiscard]] virtual std::unique_ptr<StepChannel> accept() = 0;

    /**
     * @brief Connect to the listener
     * @param channel Set to the channel when the result is OK; left as it is otherwise
     * @return OK when the channel is made
     */
    [[nodiscard]] virtual ConnectResult connect(std::unique_ptr<StepChannel> &channel) = 0;
};

} // namespace quadrille::sim
