#pragma once

#include "rc/services/abs_rc_listener.hpp"

namespace quadrille::rc
{
struct RcData;
} // namespace quadrille::rc

namespace quadrille::sim
{
class SimManager;
} // namespace quadrille::sim

namespace quadrille
{

/** @brief Gives the sticks of the pilot to the simulation, which shows them: rc does not know the
 *         simulation, nor the simulation rc */
class StickRelay final : public rc::AbsRcListener
{
  public:
    /**
     * @brief Constructor
     * @param sim The simulation of the drone; must outlive the relay
     */
    explicit StickRelay(sim::SimManager &sim);

    /**
     * @brief Pass on the sticks of a frame, or the loss of the radio
     * @note Called in a step, as SimManager::setSticks() asks.
     * @param data The data of the radio
     */
    void onRcData(const rc::RcData &data) override;

  private:
    sim::SimManager &m_sim;
};

} // namespace quadrille
