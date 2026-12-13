#include "i2c/types/transfer_result.hpp"

#include <string_view>

namespace quadrille::i2c
{

std::string_view transferResultName(TransferResult result)
{
    switch (result)
    {
        case TransferResult::OK:
            return "ok";
        case TransferResult::NACK:
            return "nack";
        case TransferResult::BUS_ERROR:
            return "bus error";
    }
    return "unknown";
}

} // namespace quadrille::i2c
