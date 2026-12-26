#include "rc/linux/usb_silence_watch.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::rc
{

void UsbSilenceWatch::restart()
{
    *this = {};
}

bool UsbSilenceWatch::isSending(std::optional<std::uint32_t> transfers,
                                act::os::Clock::time_point now)
{
    if (!transfers.has_value())
    {
        return true;
    }
    if (!m_transfers.has_value())
    {
        m_transfers = transfers;
        m_lastTransfer = now;
        return false;
    }

    const bool isLate = now - m_lastTransfer >= SILENCE;
    // The count is looked at before the time: a radio that sent since the last call is not silent,
    // however long ago that call was.
    if (*transfers != *m_transfers)
    {
        m_inARow = isLate ? 1 : m_inARow + 1;
        m_transfers = transfers;
        m_lastTransfer = now;
        m_isSending = m_isSending || m_inARow >= TRANSFERS_TO_SEND;
    }
    else if (isLate)
    {
        m_inARow = 0;
        m_isSending = false;
    }
    return m_isSending;
}

} // namespace quadrille::rc
