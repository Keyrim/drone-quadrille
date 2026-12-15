#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::i2c
{

/** @brief How a transfer ended */
enum class TransferResult : std::uint8_t
{
    OK,       ///< Every byte was written and read
    NACK,     ///< The device did not acknowledge its address or a byte
    BUS_ERROR ///< The bus failed: lost arbitration, misplaced start or stop, overrun
};

/**
 * @brief The name of a result, as it is written in the logs
 * @param result The result of a transfer
 * @return "ok", "nack" or "bus error"
 */
[[nodiscard]] std::string_view transferResultName(TransferResult result);

} // namespace quadrille::i2c
