#pragma once

#include "baro/models/baro_data.hpp"

namespace quadrille::baro
{

/** @brief What a component that takes the data of the barometer implements */
class AbsBaroListener
{
  public:
    /**
     * @brief The barometer has a sample, or a new state
     * @note Called from the thread of the object of baro, never from an interrupt: a sample at
     *       each read while MEASURING, a failed read included, except the read that loses the
     *       barometer, which gives none; and once at each change of the state. It runs in the beat
     *       of the samples: it must be short and never wait.
     * @param data The data; valid only during the call
     */
    virtual void onBaroData(const BaroData &data) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsBaroListener() = default;
};

} // namespace quadrille::baro
