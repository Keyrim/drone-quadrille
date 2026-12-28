// flight-controller, sim variant: the flight software on the laptop, the hardware played by
// Gazebo, but for the radio of the pilot, or a gamepad, plugged into the laptop by USB: the last
// one plugged in flies. Its logs go to its console, and to the backend through the reliable
// delivery, and so does its telemetry. rc, imu, baro and attitude run in the steps of the
// simulation: rc reads the radio, imu the simulated IMU and compass, baro the simulated barometer,
// attitude takes the samples of imu. flight, called by rc, arms the drone and gives the sticks to
// attitude, which gives four thrusts to motor at each sample. sim publishes the exact state of the
// drone, which no component reads. With no radio, or one that another program holds, it runs all
// the same, and no motor turns. It runs until SIGINT or SIGTERM, and ends too when its link with
// Gazebo ends.
//
// Usage: flight-controller-sim [--filter simple|kalman]
//   --filter  the filter of attitude that flies, simple when it is not given; the other one is
//             observed, its angles published only

#include "abs_sim_pilot.hpp"
#include "flying_filter.hpp"
#include "rc/linux/evdev_radio_port.hpp"
#include "rc/linux/usb_radio_backend.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "simulated_drone.hpp"
#include "time/types/clocks.hpp"

#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace
{

constexpr std::string_view PROGRAM = "flight-controller-sim";

/** @brief The pilot of the radio, or of the gamepad, plugged in by USB, who flies until a signal */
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

int main(int argc, char **argv)
{
    const std::span<char *const> args{argv, static_cast<std::size_t>(argc)};
    const std::optional<quadrille::FlyingFilter> flying =
        quadrille::flyingFilterOf(args.subspan(1));
    if (!flying.has_value())
    {
        std::cerr << "usage: " << PROGRAM << " [--filter simple|kalman]\n";
        return EXIT_FAILURE;
    }
    const quadrille::RunResult result = quadrille::runSimulatedDrone(
        PROGRAM,
        *flying,
        [](quadrille::time::Clocks clocks, quadrille::diag::DiagManager &diag) {
            return std::make_unique<UsbPilot>(clocks, diag);
        });
    // A signal is how it is meant to end.
    return result == quadrille::RunResult::FAILED ? EXIT_FAILURE : EXIT_SUCCESS;
}
