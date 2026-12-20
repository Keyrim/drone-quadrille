#pragma once

#include "diag/services/abs_log_sink.hpp"

#include <cstddef>
#include <initializer_list>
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

    /**
     * @brief Count the lines written that hold every text given
     * @param texts The texts a line must hold, each anywhere in it
     * @return The number of those lines
     */
    [[nodiscard]] std::size_t linesWith(std::initializer_list<std::string_view> texts) const
    {
        std::size_t count = 0;
        for (const std::string &line : lines)
        {
            bool all = true;
            for (const std::string_view text : texts)
            {
                all = all && line.find(text) != std::string::npos;
            }
            count += all ? 1 : 0;
        }
        return count;
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    std::vector<std::string> lines;           ///< The lines written, in order
};

} // namespace quadrille::diag
