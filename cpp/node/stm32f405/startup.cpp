// Boot of the STM32F405: the vector table, and the reset handler that prepares the memory and
// calls main(). Only the exceptions of the core are in the table: no interrupt of a peripheral
// is enabled yet.

#include <algorithm>
#include <cstdint>
#include <span>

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
    [[noreturn]] void Default_Handler();
}

int main();

namespace
{

using Handler = void (*)();

/** @brief The exceptions of the Cortex-M4, in the order the core reads them. */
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

    __libc_init_array();
    main();

    // main() never returns on the board; if it does, stop here.
    for (;;)
    {
    }
}

extern "C" [[noreturn]] void Default_Handler()
{
    for (;;)
    {
    }
}

[[gnu::section(".isr_vector"), gnu::used]] const VectorTable VECTOR_TABLE = {
    .initialStack = &_estack,
    .reset = Reset_Handler,
    .nmi = Default_Handler,
    .hardFault = Default_Handler,
    .memManage = Default_Handler,
    .busFault = Default_Handler,
    .usageFault = Default_Handler,
    .reserved7 = nullptr,
    .reserved8 = nullptr,
    .reserved9 = nullptr,
    .reserved10 = nullptr,
    .svCall = Default_Handler,
    .debugMonitor = Default_Handler,
    .reserved13 = nullptr,
    .pendSv = Default_Handler,
    .sysTick = Default_Handler,
};
