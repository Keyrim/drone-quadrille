#include "stick_relay.hpp"

#include "rc/models/rc_data.hpp"
#include "rc/types/rc_state.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/types/sticks_state.hpp"

namespace quadrille
{

StickRelay::StickRelay(sim::SimManager &sim)
    : m_sim(sim)
{
}

void StickRelay::onRcData(const rc::RcData &data)
{
    if (data.state == rc::RcState::LOST)
    {
        m_sim.setSticks({.state = sim::SticksState::LOST});
    }
    else if (data.commands.has_value())
    {
        m_sim.setSticks({.state = sim::SticksState::RECEIVING,
                         .roll = data.commands->roll,
                         .pitch = data.commands->pitch,
                         .yaw = data.commands->yaw,
                         .throttle = data.commands->throttle});
    }
    // Else the state changed, and the frame that made it change comes next, with the sticks.
}

} // namespace quadrille
