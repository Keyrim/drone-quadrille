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
     * @brief Find the link that holds the IMU, and ask Gazebo for its speed, which it gives from
     *        the next physics on; the reason of a failure is logged
     * @param model The entity of the drone
     * @param ecm The entities of the world
     * @return OK when the state can be read
     */
    [[nodiscard]] MakeResult make(gz::sim::Entity model, gz::sim::EntityComponentManager &ecm);

    /**
     * @brief Read the state, after the physics of a step; to be called only once make() returned
     *        OK
     *
     * While the link moves by less than about 1 µm in a step, as when it lands, Gazebo does not
     * give its speed again: that of an earlier step stays.
     * @param ecm The entities of the world
     * @return The state after this step
     */
    [[nodiscard]] ExactState read(const gz::sim::EntityComponentManager &ecm) const;

  private:
    gz::sim::Entity m_link{gz::sim::kNullEntity}; ///< Of the link that holds the IMU
    gz::sim::Entity m_imu{gz::sim::kNullEntity};  ///< Of the IMU, which has the rate
};

} // namespace quadrille::sim
