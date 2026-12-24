#pragma once

#include "sim/services/abs_step_transport.hpp"

#include <cstdint>
#include <memory>

namespace quadrille::sim
{

/**
 * @brief The link of a step over UDP, on 127.0.0.1 only
 *
 * UDP does without a connection: connect() knocks at the port with one byte, and accept() answers
 * from it the port of a socket made for that drone, which connect() then keeps.
 */
class UdpStepTransport final : public AbsStepTransport
{
  public:
    /**
     * @brief Make the transport of a port
     * @param port The port of the listener; 0 lets listen() take a free one
     */
    explicit UdpStepTransport(std::uint16_t port);

    /** @brief Close the listener */
    ~UdpStepTransport() override;

    UdpStepTransport(const UdpStepTransport &) = delete;
    UdpStepTransport &operator=(const UdpStepTransport &) = delete;
    UdpStepTransport(UdpStepTransport &&) = delete;
    UdpStepTransport &operator=(UdpStepTransport &&) = delete;

    [[nodiscard]] ListenResult listen() override;
    [[nodiscard]] std::unique_ptr<StepChannel> accept() override;
    [[nodiscard]] ConnectResult connect(std::unique_ptr<StepChannel> &channel) override;

    /**
     * @brief Get the port of the listener
     * @return The port given to the constructor, or the one listen() took for 0
     */
    [[nodiscard]] std::uint16_t port() const;

  private:
    std::uint16_t m_port;
    int m_listener{-1}; ///< -1 before listen()
};

} // namespace quadrille::sim
