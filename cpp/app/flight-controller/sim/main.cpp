// flight-controller, sim variant: the flight software on the laptop, the hardware played by
// Gazebo, but for the radio of the pilot, plugged into the laptop by USB. Its logs go to its
// console, and to the backend through the reliable delivery, and so does its telemetry. rc, imu,
// baro and attitude run in the steps of the simulation: rc reads the radio, imu the simulated IMU
// and compass, baro the simulated barometer, attitude takes the samples of imu. flight, called by
// rc, arms the drone and gives the sticks to attitude, which gives four thrusts to motor at each
// sample. sim publishes the exact state of the drone, which no component reads. With no radio, or
// one that another program holds, it runs all the same, and no motor turns. It runs until SIGINT or
// SIGTERM, and ends too when its link with Gazebo ends.

#include "abs_sim_pilot.hpp"
#include "rc/linux/evdev_radio_port.hpp"
#include "rc/linux/usb_radio_backend.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "simulated_drone.hpp"
#include "time/types/clocks.hpp"

#include <cstdlib>
#include <memory>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace
{

/** @brief The pilot of the radio plugged in by USB, who flies until a signal */
class UsbPilot final : public quadrille::AbsSimPilot
{
  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers; must outlive the pilot
     * @param diag The logs; must outlive the pilot
     */
    UsbPilot(quadrille::time::Clocks clocks, quadrille::diag::DiagManager &diag)
        : m_radio(clocks, diag, m_port)
    {
    }

    /** @copydoc quadrille::AbsSimPilot::radio */
    [[nodiscard]] quadrille::rc::AbsRcBackend &radio() override
    {
        return m_radio;
    }

    /** @copydoc quadrille::AbsSimPilot::stop */
    void stop() override
    {
        m_radio.stop();
    }

    /** @return GOES_ON, always */
    [[nodiscard]] Look look(bool /*isConfigured*/) override
    {
        return Look::GOES_ON;
    }

  private:
    quadrille::rc::EvdevRadioPort m_port;
    quadrille::rc::UsbRadioBackend m_radio;
};

} // namespace

int main()
{
    const quadrille::RunResult result = quadrille::runSimulatedDrone(
        "flight-controller-sim",
        [](quadrille::time::Clocks clocks, quadrille::diag::DiagManager &diag) {
            return std::make_unique<UsbPilot>(clocks, diag);
        });
    // A signal is how it is meant to end.
    return result == quadrille::RunResult::FAILED ? EXIT_FAILURE : EXIT_SUCCESS;
}
