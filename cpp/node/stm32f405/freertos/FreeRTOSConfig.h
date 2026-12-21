/* The configuration of FreeRTOS on the flight controller board (ADR-0002). Read by the kernel, in
 * C, and by the code that includes FreeRTOS.h. */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* SystemCoreClock: the frequency of the core clock, defined by the start-up of the node. */
#include <system_stm32f4xx.h>

/* Scheduling */
#define configUSE_PREEMPTION 1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configCPU_CLOCK_HZ (SystemCoreClock)
#define configTICK_RATE_HZ 1000
#define configTICK_TYPE_WIDTH_IN_BITS TICK_TYPE_WIDTH_32_BITS
#define configMAX_PRIORITIES 8
#define configMINIMAL_STACK_SIZE 128
#define configMAX_TASK_NAME_LEN 16
#define configIDLE_SHOULD_YIELD 1
#define configUSE_TASK_NOTIFICATIONS 1
/* Two notifications per task: act_os keeps the last one, nothing of cpp/ uses it. */
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 2
#define configUSE_MUTEXES 1
/* Recursive mutexes: act_os locks with them. */
#define configUSE_RECURSIVE_MUTEXES 1
#define configUSE_COUNTING_SEMAPHORES 0
#define configQUEUE_REGISTRY_SIZE 0
#define configUSE_TIMERS 0
#define configUSE_CO_ROUTINES 0
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0

/* Memory: no allocation by the kernel (rules/coding-rules/cpp.md, CPP-7). Every object of the
 * kernel is given its memory; the kernel gives that of its idle task itself. */
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0
#define configKERNEL_PROVIDED_STATIC_MEMORY 1

/* Checks: a stack overflow or a failed assertion stops the board, where a debugger finds it. */
#define configCHECK_FOR_STACK_OVERFLOW 2
#define configASSERT(condition)                                                                    \
    if (!(condition))                                                                              \
    {                                                                                              \
        taskDISABLE_INTERRUPTS();                                                                  \
        for (;;)                                                                                   \
        {                                                                                          \
        }                                                                                          \
    }

/* Interrupt priorities: 4 bits on the STM32F4, 0 the most urgent. An interrupt that calls the
 * kernel (a ...FromISR function) has a priority of 5 to 15; 0 to 4 are for the interrupts that
 * never call it. */
#define configPRIO_BITS 4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY                                                            \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY                                                       \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* The handlers of the port, under the names of the vector table of the node. */
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

/* The functions of the API that are built */
/* act_os deletes its threads and reads the holder of a mutex. */
#define INCLUDE_vTaskDelete 1
#define INCLUDE_xSemaphoreGetMutexHolder 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_vTaskDelayUntil 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1

#endif /* FREERTOS_CONFIG_H */
