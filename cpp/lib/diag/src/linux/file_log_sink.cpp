#include "diag/linux/file_log_sink.hpp"

#include "diag/services/abs_log_sink.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <string>
#include <string_view>
#include <utility>

namespace quadrille::diag
{

namespace
{

    /** @brief The rights of a file made: read and write for its owner, read for the others */
    constexpr mode_t FILE_MODE = S_IRUSR | S_IWUSR | S_IRGRP | S_IROTH;

} // namespace

FileLogSink::FileLogSink(std::string path)
    : m_path(std::move(path))
{
}

FileLogSink::~FileLogSink()
{
    if (m_file != -1)
    {
        ::close(m_file);
    }
}

AbsLogSink::StartResult FileLogSink::start()
{
    if (m_file != -1)
    {
        return StartResult::OK;
    }
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg): open() is variadic
    m_file = ::open(m_path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, FILE_MODE);
    return m_file == -1 ? StartResult::NO_OUTPUT : StartResult::OK;
}

void FileLogSink::write(std::string_view line)
{
    // A line that cannot be written is lost: a log never fails its caller.
    [[maybe_unused]] const ssize_t written = ::write(m_file, line.data(), line.size());
}

} // namespace quadrille::diag
