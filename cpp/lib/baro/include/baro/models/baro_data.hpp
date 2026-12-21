#pragma once

#include "baro/models/baro_measures.hpp"
#include "baro/types/baro_state.hpp"

#include <act_os/clock.hpp>

namespace quadrille::baro
{

/** @brief The data of the barometer: a sample, or a change of its state */
struct BaroData
{
    BaroState state{BaroState::STARTING}; ///< The state of the barometer
    /**
     * @brief On the logical clock: a sample, the time when the thread of baro takes its read due;
     *        a change of state, the time of the change
     */
    act::os::Clock::time_point time;
    /** @brief The values; each empty when not measured: not MEASURING, or the read failed */
    BaroMeasures measures;
};

} // namespace quadrille::baro
