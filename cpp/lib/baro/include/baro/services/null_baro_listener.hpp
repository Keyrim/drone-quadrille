#pragma once

#include "baro/services/abs_baro_listener.hpp"

namespace quadrille::baro
{

struct BaroData;

/** @brief A listener of baro that does nothing */
class NullBaroListener final : public AbsBaroListener
{
  public:
    /** @brief Ignore the data */
    void onBaroData(const BaroData & /*data*/) override
    {
    }
};

} // namespace quadrille::baro
