// Boot of the STM32F405: the vector table, and the reset handler that prepares the memory and
// calls main(). Only the exceptions of the core are in the table: no interrupt of a peripheral
// is enabled yet.

#include <cstdint>

extern "C" {

// Defined by the linker script.
extern std::uint32_t _estack;
extern std::uint32_t _sidata;
extern std::uint32_t _sdata;
extern std::uint32_t _edata;
extern std::uint32_t _sbss;
extern std::uint32_t _ebss;

void __libc_init_array();
int main();

[[noreturn]] void Reset_Handler();
[[noreturn]] void Default_Handler();
}

namespace {

// Coprocessor access control register of the core: grants full access to the FPU.
volatile std::uint32_t& cpacr = *reinterpret_cast<volatile std::uint32_t*>(0xE000ED88);
constexpr std::uint32_t cpacr_fpu_full_access = 0xFu << 20;

using Handler = void (*)();

}  // namespace

extern "C" [[noreturn]] void Reset_Handler()
{
    // The FPU first: the code is built hard float, and any of it may use the FPU.
    cpacr |= cpacr_fpu_full_access;
    asm volatile("dsb\n isb" ::: "memory");

    for (std::uint32_t *src = &_sidata, *dst = &_sdata; dst < &_edata;) {
        *dst++ = *src++;
    }
    for (std::uint32_t* dst = &_sbss; dst < &_ebss;) {
        *dst++ = 0;
    }

    __libc_init_array();  // the constructors of the static objects
    main();

    // main() never returns on the board; if it does, stop here.
    for (;;) {
    }
}

extern "C" [[noreturn]] void Default_Handler()
{
    for (;;) {
    }
}

// The exceptions of the Cortex-M4, in the order of the architecture. A null entry is reserved.
[[gnu::section(".isr_vector"), gnu::used]] const Handler vector_table[] = {
    reinterpret_cast<Handler>(&_estack),  // initial main stack pointer
    Reset_Handler,
    Default_Handler,  // NMI
    Default_Handler,  // HardFault
    Default_Handler,  // MemManage
    Default_Handler,  // BusFault
    Default_Handler,  // UsageFault
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    Default_Handler,  // SVCall
    Default_Handler,  // DebugMonitor
    nullptr,
    Default_Handler,  // PendSV
    Default_Handler,  // SysTick
};
