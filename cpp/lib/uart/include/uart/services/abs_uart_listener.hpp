#pragma once

namespace quadrille::uart
{

/** @brief What a UART port calls when bytes came */
class AbsUartListener
{
  public:
    /**
     * @brief Called by the port, from an interrupt: bytes came, at the half or at the end of the
     *        ring, or the line went idle
     * @note It only tells; the bytes are taken with AbsUartPort::takeReceived().
     */
    virtual void onReceivedFromInterrupt() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsUartListener() = default;
};

} // namespace quadrille::uart
