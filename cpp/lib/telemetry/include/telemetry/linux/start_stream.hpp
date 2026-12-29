#pragma once

#include "datalink/types/node_id.hpp"
#include "diag/services/logger.hpp"
#include "telemetry.pb.h"
#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/linux/abs_telemetry_writer.hpp"
#include "telemetry/linux/row_reorder.hpp"
#include "telemetry/linux/start_info.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::telemetry
{

/**
 * @brief One start of one drone on the ground: keeps its descriptions, then turns its blocks
 *        into rows in order of time, and writes them
 * @note The description of a group comes in parts, in any order and under any configuration.
 *       Once every channel of every group came, the writer is opened with the groups, and given
 *       the rates of each configuration of which a part of every group came. A block that comes
 *       before is held, as it came, up to MAX_HELD_BLOCKS, then decoded; past that it is
 *       dropped, counted and logged once. No datalink and no thread: the caller calls it from one
 *       thread at a time.
 */
class StartStream
{
  public:
    /** @brief The most blocks of samples held while the description is not whole: 24 MB, over 20 s
     *         at a megabyte a second; the description of 500 channels takes one to two */
    static constexpr std::size_t MAX_HELD_BLOCKS = 16384;

    /**
     * @brief Constructor
     * @param logger The logger of telemetry; must outlive the stream
     * @param writer Where the rows go; must outlive the stream
     * @param drone The identity of the drone
     * @param start The number of its start
     */
    StartStream(diag::Logger &logger,
                AbsTelemetryWriter &writer,
                datalink::NodeId drone,
                std::uint32_t start);

  public:
    /**
     * @brief Take a part of the description of a group; a part that is broken, or that does not
     *        match what is held of its group, is dropped with a warning; a channel that came
     *        already is kept as it first came
     * @param description The part
     */
    void takeDescription(const telemetry_Description &description);

    /**
     * @brief Take a block of samples; a block that does not decode is logged once per start,
     *        and dropped
     * @param block Its bytes, copied when it is held
     */
    void takeSamples(std::span<const std::uint8_t> block);

    /** @brief Write every row held, and leave the writer open: the drone is lost */
    void writeHeld();

    /** @brief Write every row held, then close the writer; the stream takes nothing more */
    void flush();

    /**
     * @brief Count the blocks dropped for want of a description
     * @return The blocks
     */
    [[nodiscard]] std::uint32_t blocksDropped() const;

  private:
    /** @brief Where the stream is */
    enum class State : std::uint8_t
    {
        WAITING, ///< Not every group is described: the writer is not open
        OPEN,    ///< The writer is open
        FAILED,  ///< The writer did not open: the rows are dropped
        CLOSED   ///< flush() was called
    };

    /** @brief A group as its parts tell it */
    struct Group
    {
        GroupInfo info;         ///< Its channels are all there, empty until their part came
        std::vector<bool> came; ///< Which channels came
        std::size_t missing{0}; ///< How many did not
    };

    /** @brief The rates one configuration applied, as its descriptions tell them */
    struct ConfigRates
    {
        std::vector<std::uint16_t> appliedHz; ///< By group; filled as the descriptions come
        std::vector<bool> described;          ///< Which groups of the configuration came
        std::size_t count{0};                 ///< How many came
        bool given{false};                    ///< The writer was told
    };

    /** @brief Check a part, and fix the count of groups with the first @return Whether */
    [[nodiscard]] bool accept(const telemetry_Description &description);

    /** @brief Keep the channels of an accepted part; the first part of a group makes it */
    void keep(const telemetry_Description &part);

    /** @brief Open the writer when no group misses a channel, and give the configurations whole */
    void advance();

    /** @brief Open the writer, then decode the blocks held */
    void open();

    /** @brief Tell the writer the configurations whole that it was not told */
    void giveConfigs();

    /** @brief Turn a block into rows, held by the reorder, and write those that are ready */
    void decode(std::span<const std::uint8_t> block);

    /** @brief Write rows, logging the first failure */
    void write(const std::vector<GroundRow> &rows);

  private:
    diag::Logger &m_logger;
    AbsTelemetryWriter &m_writer;
    datalink::NodeId m_drone;
    std::uint32_t m_start;
    State m_state{State::WAITING};
    std::vector<std::optional<Group>> m_groups;     ///< By index; its size is the count of groups
    std::map<std::uint32_t, ConfigRates> m_configs; ///< By number of configuration
    std::array<std::uint8_t, MAX_GROUPS> m_channels{}; ///< The channels of each group
    std::vector<std::vector<std::uint8_t>> m_held;     ///< The blocks held, in order of arrival
    RowReorder m_reorder;
    std::uint32_t m_carriedLost{0}; ///< Lost of blocks with no row, for the next row
    std::uint32_t m_dropped{0};     ///< The blocks dropped for want of a description
    bool m_loggedDecode{false};     ///< A block that does not decode was logged
    bool m_loggedWrite{false};      ///< A failed write was logged
};

} // namespace quadrille::telemetry
