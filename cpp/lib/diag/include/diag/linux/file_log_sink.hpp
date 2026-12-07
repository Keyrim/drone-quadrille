#pragma once

#include "diag/services/abs_log_sink.hpp"

#include <string>
#include <string_view>

namespace quadrille::diag
{

/**
 * @brief A sink that appends the lines to a file of the laptop
 * @note One write() of POSIX per line, on a file opened with O_APPEND: the lines of two threads
 *       never mix, and two runs on one file follow each other.
 */
class FileLogSink : public AbsLogSink
{
  public:
    /**
     * @brief Constructor
     * @param path The file; opened by start()
     */
    explicit FileLogSink(std::string path);

    /** @brief Close the file */
    ~FileLogSink() override;

    FileLogSink(const FileLogSink &) = delete;
    FileLogSink(FileLogSink &&) = delete;
    FileLogSink &operator=(const FileLogSink &) = delete;
    FileLogSink &operator=(FileLogSink &&) = delete;

  public:
    /**
     * @brief Open the file: created if it is not there, appended to if it is
     * @return OK if the file is open, NO_OUTPUT if it cannot be opened, in a folder that is not
     *         there for instance
     */
    [[nodiscard]] StartResult start() override;

    /**
     * @brief Append a line to the file, in one call
     * @param line The line, its end of line included
     */
    void write(std::string_view line) override;

  private:
    std::string m_path;
    int m_file{-1};
};

} // namespace quadrille::diag
