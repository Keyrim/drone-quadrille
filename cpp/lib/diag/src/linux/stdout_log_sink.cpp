#include "diag/linux/stdout_log_sink.hpp"

#include "diag/services/abs_log_sink.hpp"

#include <sys/types.h>
#include <unistd.h>

#include <string_view>

namespace quadrille::diag
{

AbsLogSink::StartResult StdoutLogSink::start()
{
    return StartResult::OK;
}

void StdoutLogSink::write(std::string_view line)
{
    // A line that cannot be written is lost: a log never fails its caller.
    [[maybe_unused]] const ssize_t written = ::write(STDOUT_FILENO, line.data(), line.size());
}

} // namespace quadrille::diag
