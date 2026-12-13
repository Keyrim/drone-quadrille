#include "datalink/stm32f405/hardware_identity.hpp"

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/hardware_identity.hpp"

#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_rng.h>

#include <array>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{
namespace
{

    /** @brief The reads of the status of the RNG for one word, at the most: a word takes 40
     *         periods of its clock of 48 MHz, under 1 us, and a read a few cycles at 168 MHz */
    constexpr std::uint32_t RNG_POLLS = 10'000;

    /** @brief The tries of the RNG for one word, each after a restart but the first */
    constexpr std::uint32_t RNG_TRIES = 3;

    // The address of the peripheral, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief The RNG of the STM32 */
    RNG_TypeDef *rng()
    {
        return RNG;
    }

    /** @brief The three words of the unique ID of the STM32, read at UID_BASE */
    std::array<std::uint32_t, UNIQUE_ID_WORDS> uniqueId()
    {
        const std::span<const volatile std::uint32_t, UNIQUE_ID_WORDS> words{
            reinterpret_cast<const volatile std::uint32_t *>(UID_BASE),
            UNIQUE_ID_WORDS};
        return {words[0], words[1], words[2]};
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief Tell whether the RNG is in a seed or a clock error */
    bool rngInError()
    {
        return LL_RNG_IsActiveFlag_SECS(rng()) != 0U || LL_RNG_IsActiveFlag_CECS(rng()) != 0U;
    }

    /** @brief Restart the RNG after an error: its flags cleared, then RNGEN cleared and set
     *         (RM0090, 24.3.3) */
    void restartRng()
    {
        LL_RNG_ClearFlag_SEIS(rng());
        LL_RNG_ClearFlag_CEIS(rng());
        LL_RNG_Disable(rng());
        LL_RNG_Enable(rng());
    }

    /**
     * @brief Draw a word from the RNG, started: read once DRDY is set, dropped when a seed or a
     *        clock error came with it, as a word of a seed error may lack entropy (RM0090, 24.3.3)
     * @param word Where the word is written, when the result is OK
     * @return OK, or NO_WORD after RNG_TRIES tries, each restarting the RNG after an error or a
     *         wait of RNG_POLLS reads
     */
    DrawResult drawWord(std::uint32_t &word)
    {
        for (std::uint32_t tryCount = 0; tryCount < RNG_TRIES; ++tryCount)
        {
            for (std::uint32_t poll = 0; poll < RNG_POLLS && !rngInError(); ++poll)
            {
                if (LL_RNG_IsActiveFlag_DRDY(rng()) != 0U)
                {
                    const std::uint32_t drawn = LL_RNG_ReadRandData32(rng());
                    if (!rngInError())
                    {
                        word = drawn;
                        return DrawResult::OK;
                    }
                    break;
                }
            }
            restartRng();
        }
        return DrawResult::NO_WORD;
    }

} // namespace

DrawResult drawRandomWord(std::uint32_t &word)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_RNG);
    LL_RNG_Enable(rng());
    const DrawResult result = drawWord(word);
    LL_RNG_Disable(rng());
    LL_AHB2_GRP1_DisableClock(LL_AHB2_GRP1_PERIPH_RNG);
    return result;
}

ReadIdentityResult readHardwareIdentity(NodeType type, NodeIdentity &identity)
{
    std::uint32_t start = 0;
    if (drawRandomWord(start) != DrawResult::OK)
    {
        return ReadIdentityResult::NO_START_NUMBER;
    }
    const std::array<std::uint32_t, UNIQUE_ID_WORDS> words = uniqueId();
    identity = NodeIdentity{.id = identityFromUniqueId(words), .type = type, .start = start};
    return ReadIdentityResult::OK;
}

} // namespace quadrille::datalink
