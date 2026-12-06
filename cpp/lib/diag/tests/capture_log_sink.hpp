#pragma once

#include "diag/services/abs_log_sink.hpp"

#include <string>
#include <string_view>
#include <vector>

namespace quadrille::diag
{

/** @brief A sink for the tests: keeps every line written, and starts as the test says */
class CaptureLogSink : public AbsLogSink
{
  public:
    [[nodiscard]] StartResult start() override
    {
        return startResult;
    }

    void write(std::string_view line) override
    {
        lines.emplace_back(line);
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    std::vector<std::string> lines;           ///< The lines written, in order
};

} // namespace quadrille::diag
