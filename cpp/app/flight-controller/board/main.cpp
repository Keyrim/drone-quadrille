// flight-controller, board variant: the flight software on the flight controller board.

#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"

#include <FreeRTOS.h>
#include <task.h>

namespace
{

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemClockDriver{timeCounter,
                                                       quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalClockDriver{timeCounter,
                                                        quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

} // namespace

int main()
{
    if (!timeManager.init())
    {
        for (;;)
        {
        }
    }
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    for (;;)
    {
    }
}
