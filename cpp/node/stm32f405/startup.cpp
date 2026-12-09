// Boot of the STM32F405: the vector table, and the reset handler that prepares the memory and
// calls main(). Every handler is weak, named as in CMSIS, and stops in Default_Handler until the
// code that owns its exception or its interrupt defines it: FreeRTOS for SVC_Handler,
// PendSV_Handler and SysTick_Handler, a driver for the interrupt of its peripheral.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_pwr.h"
#include "stm32f4xx_ll_rcc.h"
#include "stm32f4xx_ll_system.h"

extern "C"
{
    // Defined by the linker script.
    extern std::uint32_t _estack;
    extern std::uint32_t _sidata;
    extern std::uint32_t _sdata;
    extern std::uint32_t _edata;
    extern std::uint32_t _sbss;
    extern std::uint32_t _ebss;

    // The constructors of the static objects, run by newlib, which names it.
    void __libc_init_array(); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)

    [[noreturn]] void Reset_Handler();
    [[noreturn]] void Default_Handler() noexcept;

    // NOLINTBEGIN(readability-identifier-naming): the names of CMSIS, which the code that
    // defines a handler uses.
    [[noreturn]] void NMI_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void HardFault_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void MemManage_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void BusFault_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void UsageFault_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void SVC_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DebugMon_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void PendSV_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void SysTick_Handler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void WWDG_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void PVD_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TAMP_STAMP_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void RTC_WKUP_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void FLASH_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void RCC_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI0_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI1_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI2_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI3_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI4_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream0_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream1_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream2_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream3_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream4_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream5_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream6_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void ADC_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN1_TX_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN1_RX0_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN1_RX1_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN1_SCE_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI9_5_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM1_BRK_TIM9_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM1_UP_TIM10_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM1_TRG_COM_TIM11_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM1_CC_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM2_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM3_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM4_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void I2C1_EV_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void I2C1_ER_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void I2C2_EV_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void I2C2_ER_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void SPI1_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void SPI2_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void USART1_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void USART2_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void USART3_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void EXTI15_10_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void RTC_Alarm_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void OTG_FS_WKUP_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM8_BRK_TIM12_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM8_UP_TIM13_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM8_TRG_COM_TIM14_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM8_CC_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA1_Stream7_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void FSMC_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void SDIO_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM5_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void SPI3_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void UART4_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void UART5_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM6_DAC_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void TIM7_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream0_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream1_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream2_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream3_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream4_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN2_TX_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN2_RX0_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN2_RX1_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void CAN2_SCE_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void OTG_FS_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream5_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream6_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void DMA2_Stream7_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void USART6_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void I2C3_EV_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void I2C3_ER_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void OTG_HS_EP1_OUT_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void OTG_HS_EP1_IN_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void OTG_HS_WKUP_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void OTG_HS_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void HASH_RNG_IRQHandler() noexcept
        __attribute__((weak, alias("Default_Handler")));
    [[noreturn]] void FPU_IRQHandler() noexcept __attribute__((weak, alias("Default_Handler")));
    // NOLINTEND(readability-identifier-naming)

    /**
     * @brief The frequency of the core clock, HCLK, in Hz, named as in CMSIS
     * @note The reset value: the internal oscillator, HSI, at 16 MHz, with no prescaler.
     *       Reset_Handler() sets it to the 168 MHz of the PLL, once it moved the core to it.
     */
    // NOLINTNEXTLINE(readability-identifier-naming,cppcoreguidelines-avoid-non-const-global-variables)
    std::uint32_t SystemCoreClock = 16'000'000U; // NOLINT(*-magic-numbers): the HSI, at reset
}

int main();

namespace
{

using Handler = void (*)();

/** @brief The number of interrupts of the peripherals of the STM32F405. */
constexpr std::size_t INTERRUPT_COUNT = 82;

/** @brief The exceptions of the Cortex-M4, then the interrupts, in the order the core reads them.
 */
struct VectorTable
{
    const std::uint32_t *initialStack;
    Handler reset;
    Handler nmi;
    Handler hardFault;
    Handler memManage;
    Handler busFault;
    Handler usageFault;
    Handler reserved7;
    Handler reserved8;
    Handler reserved9;
    Handler reserved10;
    Handler svCall;
    Handler debugMonitor;
    Handler reserved13;
    Handler pendSv;
    Handler sysTick;
    std::array<Handler, INTERRUPT_COUNT> interrupts;
};

/** @brief Address of CPACR, the coprocessor access control register of the core. */
constexpr std::uintptr_t CPACR_ADDRESS = 0xE000ED88U;

/** @brief Full access to the FPU, coprocessors 10 and 11, in CPACR. */
constexpr std::uint32_t CPACR_FPU_FULL_ACCESS = 0xFU << 20U;

/** @brief CPACR, the coprocessor access control register of the core. */
volatile std::uint32_t &cpacr()
{
    // A register of the core, at a fixed address.
    // NOLINTNEXTLINE(*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
    return *reinterpret_cast<volatile std::uint32_t *>(CPACR_ADDRESS);
}

/** @brief The frequency of the core clock, HCLK, once the clocks are set, in Hz */
constexpr std::uint32_t CORE_CLOCK_HZ = 168'000'000U;

/** @brief The multiplier N of the PLL: 2 MHz in, 336 MHz out of the VCO */
constexpr std::uint32_t PLL_MULTIPLIER_N = 168U;

/** @brief The loops of the wait for the HSE or for the PLL to be ready: far more than they need */
constexpr std::uint32_t CLOCK_READY_LOOPS = 1'000'000U;

/** @brief Stop the board where a debugger shows it: the HSE or the PLL did not come */
[[noreturn]] [[gnu::noinline]] void clockFailed()
{
    for (;;)
    {
    }
}

/** @brief Wait, for a bounded time, until a flag of the RCC is set, or stop the board */
template <typename Ready>
void waitReadyOrStop(Ready ready)
{
    for (std::uint32_t loop = 0; loop < CLOCK_READY_LOOPS; ++loop)
    {
        if (ready())
        {
            return;
        }
    }
    clockFailed();
}

/**
 * @brief Set the clocks: SYSCLK 168 MHz from the 8 MHz crystal through the main PLL
 * @note HSE 8 MHz, PLL M = 4 (2 MHz), N = 168 (336 MHz), P = 2 (SYSCLK 168 MHz), Q = 7 (48 MHz
 *       for the RNG, USB and SDIO); AHB /1, APB1 /4 (42 MHz, its timers 84 MHz), APB2 /2 (84 MHz,
 *       its timers 168 MHz). The flash gets its 5 wait states, the prefetch and the caches before
 *       the core moves to the PLL. Runs from the HSI, before the static objects are made.
 */
void setClocks()
{
    LL_RCC_HSE_Enable();
    waitReadyOrStop([] { return LL_RCC_HSE_IsReady() != 0U; });

    // The regulator is on scale 1 from reset, the one 168 MHz needs: stated, not left implicit.
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
    LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE1);

    LL_FLASH_SetLatency(LL_FLASH_LATENCY_5);
    LL_FLASH_EnablePrefetch();
    LL_FLASH_EnableInstCache();
    LL_FLASH_EnableDataCache();

    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSE,
                                LL_RCC_PLLM_DIV_4,
                                PLL_MULTIPLIER_N,
                                LL_RCC_PLLP_DIV_2);
    LL_RCC_PLL_ConfigDomain_48M(LL_RCC_PLLSOURCE_HSE,
                                LL_RCC_PLLM_DIV_4,
                                PLL_MULTIPLIER_N,
                                LL_RCC_PLLQ_DIV_7);
    LL_RCC_PLL_Enable();
    waitReadyOrStop([] { return LL_RCC_PLL_IsReady() != 0U; });

    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_4);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_2);

    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
    waitReadyOrStop([] { return LL_RCC_GetSysClkSource() == LL_RCC_SYS_CLKSOURCE_STATUS_PLL; });

    SystemCoreClock = CORE_CLOCK_HZ;
}

} // namespace

extern "C" [[noreturn]] void Reset_Handler()
{
    // The FPU first: the code is built hard float, and any of it may use the FPU. The barriers
    // make the next instructions see the new access, as the architecture requires.
    cpacr() |= CPACR_FPU_FULL_ACCESS;       // NOLINT(clang-analyzer-core.FixedAddressDereference)
    asm volatile("dsb\n isb" ::: "memory"); // NOLINT(hicpp-no-assembler)

    // The initialised data, from the flash; then the data initialised to zero.
    const std::span<std::uint32_t> data{&_sdata, &_edata};
    std::ranges::copy(std::span<const std::uint32_t>{&_sidata, data.size()}, data.begin());
    std::ranges::fill(std::span<std::uint32_t>{&_sbss, &_ebss}, 0U);

    // The clocks after the copy of the data, which holds SystemCoreClock, and before the static
    // objects, which may read it.
    setClocks();

    __libc_init_array();
    main();

    // main() never returns on the board; if it does, stop here.
    for (;;)
    {
    }
}

// The program never ends on the board: the destructors of the static objects are never
// registered, rather than by newlib, which would allocate for them. Named by the ABI of ARM.
// NOLINTNEXTLINE(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp,readability-identifier-naming)
extern "C" int __aeabi_atexit(void * /*object*/, void (* /*destructor*/)(void *), void * /*dso*/)
{
    return 0;
}

// A pure virtual function called: a bug, which stops the board where a debugger finds it,
// rather than in abort(), which needs the system calls of newlib. Named by the ABI of C++.
// NOLINTNEXTLINE(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp,readability-identifier-naming)
extern "C" [[noreturn]] void __cxa_pure_virtual()
{
    for (;;)
    {
    }
}

// A failed assert(): a bug, which stops the board where a debugger finds it, rather than in the
// assert of newlib, which prints with the system calls of newlib. Named by newlib.
// NOLINTNEXTLINE(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp,readability-identifier-naming)
extern "C" [[noreturn]] void __assert_func(const char * /*file*/,
                                           int /*line*/,
                                           const char * /*function*/,
                                           const char * /*condition*/)
{
    for (;;)
    {
    }
}

// abort(), called by the standard library where it would throw, as std::array::at() out of
// range with no exception (CPP-5): a bug, which stops the board where a debugger finds it, rather
// than in the abort() of newlib, which needs its system calls. Never returns, as stdlib.h declares.
extern "C" void abort()
{
    for (;;)
    {
    }
}

// No memory is allocated on the board (rules/coding-rules/cpp.md, CPP-7), so none is freed. A
// class with a virtual destructor still names operator delete, in the destructor that deletes:
// this one stops the board if it is ever called, and keeps the allocator of newlib out of the
// program.
// NOLINTNEXTLINE(cert-dcl54-cpp,hicpp-new-delete-operators,misc-new-delete-overloads): new stays
void operator delete(void * /*pointer*/) noexcept
{
    for (;;)
    {
    }
}

// NOLINTNEXTLINE(cert-dcl54-cpp,hicpp-new-delete-operators,misc-new-delete-overloads): new stays
void operator delete(void * /*pointer*/, std::size_t /*size*/) noexcept
{
    for (;;)
    {
    }
}

extern "C" [[noreturn]] void Default_Handler() noexcept
{
    for (;;)
    {
    }
}

[[gnu::section(".isr_vector"), gnu::used]] const VectorTable VECTOR_TABLE = {
    .initialStack = &_estack,
    .reset = Reset_Handler,
    .nmi = NMI_Handler,
    .hardFault = HardFault_Handler,
    .memManage = MemManage_Handler,
    .busFault = BusFault_Handler,
    .usageFault = UsageFault_Handler,
    .reserved7 = nullptr,
    .reserved8 = nullptr,
    .reserved9 = nullptr,
    .reserved10 = nullptr,
    .svCall = SVC_Handler,
    .debugMonitor = DebugMon_Handler,
    .reserved13 = nullptr,
    .pendSv = PendSV_Handler,
    .sysTick = SysTick_Handler,
    // The interrupts by number, as in the reference manual (RM0090) and in IRQn_Type of CMSIS.
    .interrupts = {{
        WWDG_IRQHandler,               // 0
        PVD_IRQHandler,                // 1
        TAMP_STAMP_IRQHandler,         // 2
        RTC_WKUP_IRQHandler,           // 3
        FLASH_IRQHandler,              // 4
        RCC_IRQHandler,                // 5
        EXTI0_IRQHandler,              // 6
        EXTI1_IRQHandler,              // 7
        EXTI2_IRQHandler,              // 8
        EXTI3_IRQHandler,              // 9
        EXTI4_IRQHandler,              // 10
        DMA1_Stream0_IRQHandler,       // 11
        DMA1_Stream1_IRQHandler,       // 12
        DMA1_Stream2_IRQHandler,       // 13
        DMA1_Stream3_IRQHandler,       // 14
        DMA1_Stream4_IRQHandler,       // 15
        DMA1_Stream5_IRQHandler,       // 16
        DMA1_Stream6_IRQHandler,       // 17
        ADC_IRQHandler,                // 18
        CAN1_TX_IRQHandler,            // 19
        CAN1_RX0_IRQHandler,           // 20
        CAN1_RX1_IRQHandler,           // 21
        CAN1_SCE_IRQHandler,           // 22
        EXTI9_5_IRQHandler,            // 23
        TIM1_BRK_TIM9_IRQHandler,      // 24
        TIM1_UP_TIM10_IRQHandler,      // 25
        TIM1_TRG_COM_TIM11_IRQHandler, // 26
        TIM1_CC_IRQHandler,            // 27
        TIM2_IRQHandler,               // 28
        TIM3_IRQHandler,               // 29
        TIM4_IRQHandler,               // 30
        I2C1_EV_IRQHandler,            // 31
        I2C1_ER_IRQHandler,            // 32
        I2C2_EV_IRQHandler,            // 33
        I2C2_ER_IRQHandler,            // 34
        SPI1_IRQHandler,               // 35
        SPI2_IRQHandler,               // 36
        USART1_IRQHandler,             // 37
        USART2_IRQHandler,             // 38
        USART3_IRQHandler,             // 39
        EXTI15_10_IRQHandler,          // 40
        RTC_Alarm_IRQHandler,          // 41
        OTG_FS_WKUP_IRQHandler,        // 42
        TIM8_BRK_TIM12_IRQHandler,     // 43
        TIM8_UP_TIM13_IRQHandler,      // 44
        TIM8_TRG_COM_TIM14_IRQHandler, // 45
        TIM8_CC_IRQHandler,            // 46
        DMA1_Stream7_IRQHandler,       // 47
        FSMC_IRQHandler,               // 48
        SDIO_IRQHandler,               // 49
        TIM5_IRQHandler,               // 50
        SPI3_IRQHandler,               // 51
        UART4_IRQHandler,              // 52
        UART5_IRQHandler,              // 53
        TIM6_DAC_IRQHandler,           // 54
        TIM7_IRQHandler,               // 55
        DMA2_Stream0_IRQHandler,       // 56
        DMA2_Stream1_IRQHandler,       // 57
        DMA2_Stream2_IRQHandler,       // 58
        DMA2_Stream3_IRQHandler,       // 59
        DMA2_Stream4_IRQHandler,       // 60
        nullptr,                       // 61
        nullptr,                       // 62
        CAN2_TX_IRQHandler,            // 63
        CAN2_RX0_IRQHandler,           // 64
        CAN2_RX1_IRQHandler,           // 65
        CAN2_SCE_IRQHandler,           // 66
        OTG_FS_IRQHandler,             // 67
        DMA2_Stream5_IRQHandler,       // 68
        DMA2_Stream6_IRQHandler,       // 69
        DMA2_Stream7_IRQHandler,       // 70
        USART6_IRQHandler,             // 71
        I2C3_EV_IRQHandler,            // 72
        I2C3_ER_IRQHandler,            // 73
        OTG_HS_EP1_OUT_IRQHandler,     // 74
        OTG_HS_EP1_IN_IRQHandler,      // 75
        OTG_HS_WKUP_IRQHandler,        // 76
        OTG_HS_IRQHandler,             // 77
        nullptr,                       // 78
        nullptr,                       // 79
        HASH_RNG_IRQHandler,           // 80
        FPU_IRQHandler,                // 81
    }},
};
