#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"

#include <cstdint>
#include <vector>

namespace quadrille::esc
{

/** @brief A backend for the tests: keeps what it is given, and answers what the test says */
class FakeEscBackend final : public AbsEscBackend
{
  public:
    [[nodiscard]] StartResult start() override
    {
        ++starts;
        return startResult;
    }

    [[nodiscard]] SendResult send(const EscCommands &commands) override
    {
        sent.push_back(commands);
        return sendResult;
    }

    [[nodiscard]] std::uint32_t silences() const override
    {
        return silenceCount;
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    SendResult sendResult{SendResult::OK};    ///< What send() returns
    std::uint32_t silenceCount{0};            ///< What silences() returns
    std::uint32_t starts{0};                  ///< The calls of start()
    std::vector<EscCommands> sent;            ///< What send() was given, in order
};

} // namespace quadrille::esc
