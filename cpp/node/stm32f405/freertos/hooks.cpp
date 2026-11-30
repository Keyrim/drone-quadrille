// The functions FreeRTOS asks the program to define, with its configuration
// (FreeRTOSConfig.h).

#include <FreeRTOS.h>
#include <task.h>

/**
 * @brief Called by the kernel when it finds a stack overflowed: stops the board, where a
 *        debugger finds the task in its arguments
 */
extern "C" void vApplicationStackOverflowHook(TaskHandle_t /*task*/, char * /*name*/)
{
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}
