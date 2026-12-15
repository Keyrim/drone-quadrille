#pragma once

#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/rate_entry.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief Gathers the parts of a configuration, in any order, until it is whole
 * @note Neither copied nor moved: the paths of its entries are views into it.
 */
class ConfigAssembler
{
  public:
    /** @brief What take() did */
    enum class TakeResult : std::uint8_t
    {
        OK,       ///< The part is kept, the configuration is not whole yet
        WHOLE,    ///< The configuration is whole: entries() gives it
        MALFORMED ///< The part is not valid: it and the parts held are dropped
    };

    /** @brief The most parts of a configuration */
    static constexpr std::size_t MAX_PARTS =
        (MAX_CONFIG_ENTRIES + CONFIG_ENTRIES_PER_PART - 1) / CONFIG_ENTRIES_PER_PART;

  public:
    ConfigAssembler() = default;
    ~ConfigAssembler() = default;

    ConfigAssembler(const ConfigAssembler &) = delete;
    ConfigAssembler(ConfigAssembler &&) = delete;
    ConfigAssembler &operator=(const ConfigAssembler &) = delete;
    ConfigAssembler &operator=(ConfigAssembler &&) = delete;

  public:
    /**
     * @brief Take a part
     * @param part The part; one of another number, or of another count of parts, than the parts
     *             held starts again from it; one already held replaces it. Once the
     *             configuration is whole the parts are forgotten: a later part, of any number,
     *             starts a new assembly, and does not touch the whole.
     * @return OK, WHOLE or MALFORMED (the parts held are dropped, the last whole is kept). A part
     *         is malformed when its count of parts is 0 or above
     *         MAX_PARTS, its index is not below it, or the entries of the whole are more than
     *         MAX_CONFIG_ENTRIES.
     */
    [[nodiscard]] TakeResult take(const telemetry_Config &part);

    /**
     * @brief Get the number of the configuration held
     * @return The number of the last part taken
     */
    [[nodiscard]] std::uint32_t number() const;

    /**
     * @brief Get the entries of the configuration
     * @return The entries of the last whole configuration, in order of its parts; valid until the
     *         next WHOLE
     */
    [[nodiscard]] std::span<const RateEntry> entries() const;

  private:
    /** @brief Forget the parts held */
    void reset();

    /** @brief Set aside the entries of the parts held @return False when they are too many */
    [[nodiscard]] bool assemble();

  private:
    std::uint32_t m_number{};
    std::uint8_t m_parts{};
    std::uint32_t m_received{}; ///< Bit i: the part i is held
    std::array<telemetry_Config, MAX_PARTS> m_held{};
    std::array<std::array<char, PATH_SIZE + 1>, MAX_CONFIG_ENTRIES> m_paths{}; ///< Of the whole
    std::array<RateEntry, MAX_CONFIG_ENTRIES> m_entries{};                     ///< Of the whole
    std::size_t m_count{};
};

} // namespace quadrille::telemetry
