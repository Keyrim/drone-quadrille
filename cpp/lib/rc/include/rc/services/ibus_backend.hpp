#pragma once

#include "rc/models/rc_backend_counters.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/services/ibus_decoder.hpp"
#include "uart/services/abs_uart_listener.hpp"
#include "uart/services/abs_uart_port.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::rc
{

/**
 * @brief The backend of the iBUS receiver: it reads a UART port and decodes its bytes
 *
 * It logs nothing: it tells its listener each frame dropped, and the listener logs.
 */
class IbusBackend final : public AbsRcBackend, private uart::AbsUartListener
{
  public:
    /** @brief The baud rate of the receiver, 8N1; the port is made with it */
    static constexpr std::uint32_t BAUD{115200};
    /** @brief The size of the receive ring the port is made with: 4 frames */
    static constexpr std::size_t RECEIVE_RING_SIZE{128};

    /**
     * @brief Makes a backend over a port
     * @param port The port, made for BAUD and RECEIVE_RING_SIZE; it must outlive the backend
     */
    explicit IbusBackend(uart::AbsUartPort &port);

    /** @copydoc AbsRcBackend::start */
    [[nodiscard]] StartResult start(AbsRcBackendListener &listener) override;

    /** @copydoc AbsRcBackend::take */
    void take() override;

    /** @copydoc AbsRcBackend::counters */
    [[nodiscard]] RcBackendCounters counters() const override;

  private:
    /** @brief Tell the listener, from the interrupt of the port, that bytes came */
    void onReceivedFromInterrupt() override;

    /** Decode one piece of the bytes taken */
    void feed(std::span<const std::uint8_t> bytes);

    uart::AbsUartPort &m_port;
    IbusDecoder m_decoder;
    AbsRcBackendListener *m_listener{nullptr};
    std::uint32_t m_validFrames{0};
    std::uint32_t m_droppedFrames{0};
};

} // namespace quadrille::rc
