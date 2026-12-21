#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"

#include <cstdint>
#include <span>
#include <string_view>

namespace quadrille::telemetry
{

class TelemetryGroup;
class TelemetryTree;

/**
 * @brief A node of the tree of the groups: the root, a component, or a group; a component makes
 *        its nodes and its groups under the node it is given
 * @note A member of its owner, made at start-up, in one thread: neither copied nor moved, since
 *       the tree keeps its address. A node is linked in the list of its tree when made, and
 *       unlinked when destroyed, as a Logger is in the list of its manager.
 */
class TelemetryNode
{
  public:
    /** @brief Forget the node: the tree finds it no more */
    ~TelemetryNode();

    TelemetryNode(const TelemetryNode &) = delete;
    TelemetryNode(TelemetryNode &&) = delete;
    TelemetryNode &operator=(const TelemetryNode &) = delete;
    TelemetryNode &operator=(TelemetryNode &&) = delete;

  public:
    /**
     * @brief Make a node under this one
     * @param name The name of the node, a string literal: kept, not copied; [a-z0-9_-]
     * @return The node. A name that is not valid is not refused here: the groups under the node
     *         are refused
     */
    [[nodiscard]] TelemetryNode createNode(const char *name);

    /**
     * @brief Make a group under this node
     * @param name The name of the group, a node of its own; a string literal
     * @param naturalHz The rate at which the component publishes the group; not 0
     * @param channels The channels of the group, 1 to MAX_CHANNELS, kept, not copied: the array
     *                 and its strings outlive the group
     * @return The group. It is refused, and an error is logged, when the first configuration
     *         was applied, the groups are MAX_GROUPS already, the channels are 0 or too many, a
     *         name or its path is not valid, a unit is too long or holds a character out of the
     *         printable ASCII or `,` `"`, a scale is not finite and positive, or the natural
     *         rate is 0
     */
    [[nodiscard]] TelemetryGroup createGroup(const char *name,
                                             std::uint16_t naturalHz,
                                             std::span<const ChannelSpec> channels);

    /**
     * @brief Get the name of the node
     * @return The name; `root` for the root
     */
    [[nodiscard]] const char *name() const;

    /**
     * @brief Get the parent of the node
     * @return The parent; nullptr for the root
     */
    [[nodiscard]] const TelemetryNode *parent() const;

    /**
     * @brief Write the path of the node
     * @param buffer Where the path is written
     * @return The path: `root` for the root, else the names under the root joined by '.'; empty
     *         when it is longer than PATH_SIZE
     */
    [[nodiscard]] std::string_view path(std::span<char, PATH_SIZE + 1> buffer) const;

  private:
    friend class TelemetryGroup;
    friend class TelemetryTree;

    /**
     * @brief Constructor: link the node in the list of the tree
     * @param tree The tree of the node; must outlive it
     * @param parent The parent; nullptr for the root
     * @param name The name, a string literal
     */
    TelemetryNode(TelemetryTree &tree, const TelemetryNode *parent, const char *name);

    /**
     * @brief Test the names of the node and of its parents
     * @return True if each name under the root is valid
     */
    [[nodiscard]] bool hasValidNames() const;

  private:
    TelemetryTree &m_tree;
    const TelemetryNode *m_parent;
    const char *m_name;
    TelemetryNode *m_next;
};

} // namespace quadrille::telemetry
