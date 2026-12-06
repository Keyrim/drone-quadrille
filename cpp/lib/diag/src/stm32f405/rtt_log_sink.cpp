#include "diag/stm32f405/rtt_log_sink.hpp"

#include "diag/services/abs_log_sink.hpp"

#include <SEGGER_RTT.h>

#include <string_view>

namespace quadrille::diag
{

namespace
{

    /** @brief The up-buffer of the logs: the one RTT makes by default, that the tools read */
    constexpr unsigned LOG_BUFFER = 0;

} // namespace

AbsLogSink::StartResult RttLogSink::start()
{
    SEGGER_RTT_Init();
    return StartResult::OK;
}

void RttLogSink::write(std::string_view line)
{
    // A line that does not fit is dropped, whole: a log never waits for the J-Link.
    SEGGER_RTT_Write(LOG_BUFFER, line.data(), static_cast<unsigned>(line.size()));
}

} // namespace quadrille::diag
