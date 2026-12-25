#pragma once

#include "sim/models/exact_state.hpp"

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>

#include <cstdint>

namespace quadrille::sim
{

/** @brief The exact state of a drone in Gazebo: that of the link that holds its IMU, without the
 *         noise of its sensors */
class DroneState final
{
  public:
    /** @brief What became of a make() */
    enum class MakeResult : std::uint8_t
    {
        OK,     ///< The state can be read after the physics of a step
        NO_LINK ///< The model has no IMU held by a link
    };

    /**
     * @brief Find the link that holds the IMU, and ask Gazebo for the speed of the IMU, which it
     *        gives from the next physics on; the reason of a failure is logged
     * @param model The entity of the drone
     * @param ecm The entities of the world
     * @return OK when the state can be read
     */
    [[nodiscard]] MakeResult make(gz::sim::Entity model, gz::sim::EntityComponentManager &ecm);

    /**
     * @brief Read the state, after the physics of a step; to be called only once make() returned
     *        OK
     *
     * The speed is that of the point of the IMU, and the rate is in its axes; where the model of
     * the drone puts the IMU: docs/architecture/components/sim.md, the exact state.
     * Link::WorldLinearVelocity() is not used: it keeps the speed of an earlier step
     * while the link moves by less than about 1 µm in a step, as when the drone lands.
     * @param ecm The entities of the world
     * @return The state after this step
     */
    [[nodiscard]] ExactState read(const gz::sim::EntityComponentManager &ecm) const;

  private:
    gz::sim::Entity m_link{gz::sim::kNullEntity}; ///< Of the link that holds the IMU
    gz::sim::Entity m_imu{gz::sim::kNullEntity};  ///< Of the IMU, which has the rate and the speed
};

} // namespace quadrille::sim
