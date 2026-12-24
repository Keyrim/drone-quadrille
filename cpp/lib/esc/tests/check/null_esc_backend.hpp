#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/services/abs_esc_backend.hpp"

#include <cstdint>

namespace quadrille::esc
{

/** @brief A backend with no ESC behind it, for the programs that must turn no motor: takes every
 *         command, and keeps nothing */
class NullEscBackend final : public AbsEscBackend
{
  public:
    /** @return OK */
    [[nodiscard]] StartResult start() override
    {
        return StartResult::OK;
    }

    /** @brief Ignore the commands
     *  @return OK */
    [[nodiscard]] SendResult send(const EscCommands & /*commands*/) override
    {
        return SendResult::OK;
    }

    /** @return 0: no motor turns, so none is stopped */
    [[nodiscard]] std::uint32_t silences() const override
    {
        return 0;
    }
};

} // namespace quadrille::esc
