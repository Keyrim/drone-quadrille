#pragma once

#include "diag/services/abs_log_sink.hpp"

#include <cstdint>
#include <string_view>

namespace quadrille::diag
{

/**
 * @brief The sink of the Wi-Fi module: its USB serial port, through the USB-Serial-JTAG driver of
 *        ESP-IDF, with no wait
 * @note A line that does not fit in the buffer of the driver, as when no PC reads, is dropped
 *       whole. The console of ESP-IDF is left as it is, not moved to the driver, which would
 *       make it wait for a reader (docs/architecture/components/diag.md).
 */
class UsbSerialJtagLogSink : public AbsLogSink
{
  public:
    /** @brief The size of the buffer of the driver towards the PC, in bytes */
    static constexpr std::uint32_t TX_BUFFER_SIZE = 1024;

    /** @brief The size of the buffer from the PC, in bytes; unused, but the driver needs one */
    static constexpr std::uint32_t RX_BUFFER_SIZE = 256;

    /** @brief The size of a USB packet of the port: the buffer from the PC must be larger, or the
     *         driver refuses to install (usb_serial_jtag_driver_install() of ESP-IDF) */
    static constexpr std::uint32_t USB_PACKET_SIZE = 64;
    static_assert(RX_BUFFER_SIZE > USB_PACKET_SIZE, "the USB-Serial-JTAG driver would not install");

  public:
    /**
     * @brief Install the driver; its buffers are allocated then
     * @return OK, or NO_OUTPUT if the driver could not be installed
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Write a line to the buffer of the driver, whole or not at all, with no wait
     * @param line The line, its end of line included
     */
    void write(std::string_view line) override;
};

} // namespace quadrille::diag
