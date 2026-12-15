#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/rate_entry.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::diag
{
class Logger;
}

namespace quadrille::telemetry
{

class AbsSampleSink;
class AbsTelemetryDriver;

/**
 * @brief The tree of the nodes and the groups of a drone, as the loggers are in DiagManager:
 *        its root is `root`, a component makes its nodes and groups under it
 * @note The lock of the driver guards the count of the groups. A group made once the first
 *       configuration was applied is refused: the columns of the file on the ground never change.
 */
class TelemetryTree
{
  public:
    /** @brief What applyRates() found */
    struct ApplyOutcome
    {
        bool changed{};          ///< An applied rate changed
        std::uint32_t unknown{}; ///< Bit i: entry i names no node
    };

  public:
    /**
     * @brief Constructor: make the root
     * @param logger The logger of telemetry, where a refused group is logged as an error
     * @param sink Where the groups push their samples
     * @param driver Gives the lock that guards the count of the groups; allowed before start()
     */
    TelemetryTree(diag::Logger &logger, AbsSampleSink &sink, AbsTelemetryDriver &driver);

    /** @brief Destroyed after the nodes and the groups made under it */
    ~TelemetryTree() = default;

    TelemetryTree(const TelemetryTree &) = delete;
    TelemetryTree(TelemetryTree &&) = delete;
    TelemetryTree &operator=(const TelemetryTree &) = delete;
    TelemetryTree &operator=(TelemetryTree &&) = delete;

  public:
    /**
     * @brief Get the root of the tree
     * @return The node `root`
     */
    [[nodiscard]] TelemetryNode &root();

    /**
     * @brief Get the number of groups made
     * @return The count, at most MAX_GROUPS
     */
    [[nodiscard]] std::size_t groupCount() const;

    /**
     * @brief Get a group
     * @param index The index of the group
     * @return The group; nullptr past groupCount()
     */
    [[nodiscard]] TelemetryGroup *group(std::size_t index);

    /**
     * @brief Give each group its rate: the one of the deepest entry its path follows, 0 when
     *        none, at most its natural rate; for two entries of one path, the later
     * @param entries The entries of the configuration
     * @return Whether a rate changed, and the entries that name no node (the first 32)
     * @note In the thread of telemetry. The first call closes the tree: a group made after it
     *       is refused.
     */
    [[nodiscard]] ApplyOutcome applyRates(std::span<const RateEntry> entries);

  private:
    friend class TelemetryNode;
    friend class TelemetryGroup;

    /** @brief Why addGroup() did not add the group */
    enum class AddResult : std::uint8_t
    {
        OK,     ///< The group is added
        CLOSED, ///< The first configuration was applied
        FULL,   ///< The groups are MAX_GROUPS already
    };

    /**
     * @brief Add a group, under the lock
     * @param group The group
     * @param index Receives its index
     * @return OK, or why not
     */
    [[nodiscard]] AddResult addGroup(TelemetryGroup &group, std::uint8_t &index);

    /**
     * @brief Forget a group, under the lock
     * @param index The index of the group
     */
    void removeGroup(std::uint8_t index);

  private:
    diag::Logger &m_logger;
    AbsSampleSink &m_sink;
    AbsTelemetryDriver &m_driver;
    TelemetryNode *m_firstNode{nullptr};
    std::array<TelemetryGroup *, MAX_GROUPS> m_groups{};
    std::size_t m_count{0};
    bool m_closed{false};
    TelemetryNode m_root;
};

} // namespace quadrille::telemetry
