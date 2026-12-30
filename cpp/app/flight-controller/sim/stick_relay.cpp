#include "stick_relay.hpp"

#include "rc/models/rc_sticks_data.hpp"
#include "rc/models/rc_switches_data.hpp"
#include "rc/types/rc_state.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/types/sticks_state.hpp"

namespace quadrille
{

StickRelay::StickRelay(sim::SimManager &sim)
    : m_sim(sim)
{
}

void StickRelay::onRcSticks(const rc::RcSticksData &data)
{
    m_sim.setSticks({.state = sim::SticksState::RECEIVING,
                     .roll = data.sticks.roll,
                     .pitch = data.sticks.pitch,
                     .yaw = data.sticks.yaw,
                     .throttle = data.sticks.throttle});
}

void StickRelay::onRcSwitches(const rc::RcSwitchesData &data)
{
    // The other states need nothing: the frame that made the change comes next, with its sticks.
    if (data.state == rc::RcState::LOST)
    {
        m_sim.setSticks({.state = sim::SticksState::LOST});
    }
}

} // namespace quadrille
