#include "diag/esp32c3/usb_serial_jtag_log_sink.hpp"

#include "diag/services/abs_log_sink.hpp"

#include <driver/usb_serial_jtag.h>
#include <esp_err.h>

#include <string_view>

namespace quadrille::diag
{

AbsLogSink::StartResult UsbSerialJtagLogSink::start()
{
    usb_serial_jtag_driver_config_t config{};
    config.tx_buffer_size = TX_BUFFER_SIZE;
    config.rx_buffer_size = RX_BUFFER_SIZE;
    if (usb_serial_jtag_driver_install(&config) != ESP_OK)
    {
        return StartResult::NO_OUTPUT;
    }
    return StartResult::OK;
}

void UsbSerialJtagLogSink::write(std::string_view line)
{
    // No wait: with no PC reading, or another task writing, the line is lost rather than waited
    // for.
    usb_serial_jtag_write_bytes(line.data(), line.size(), 0);
}

} // namespace quadrille::diag
