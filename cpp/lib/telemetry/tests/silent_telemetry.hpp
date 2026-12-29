#pragma once

#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "telemetry/services/abs_sample_sink.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/services/telemetry_tree.hpp"

#include <act_os/clock.hpp>
#include <act_os/mutex.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief A telemetry that sends nothing, for the programs whose components must be given a node:
 *        a tree whose groups are never turned on, over a sink that keeps nothing
 * @note Allocates nothing: the board uses it. Made before what it is given to, and destroyed
 *       after.
 */
class SilentTelemetry final : private AbsSampleSink
{
  public:
    /**
     * @brief Constructor: make the tree
     * @param diag The logs, where a refused group is logged; must outlive this
     */
    explicit SilentTelemetry(diag::DiagManager &diag)
        : m_logger(diag.createLogger("telemetry")),
          m_tree(m_logger, *this, m_mutex)
    {
    }

    /** @brief Nothing special */
    ~SilentTelemetry() = default;

    SilentTelemetry(const SilentTelemetry &) = delete;
    SilentTelemetry(SilentTelemetry &&) = delete;
    SilentTelemetry &operator=(const SilentTelemetry &) = delete;
    SilentTelemetry &operator=(SilentTelemetry &&) = delete;

  public:
    /**
     * @brief Get the root of the tree
     * @return The node `root`
     */
    [[nodiscard]] TelemetryNode &root()
    {
        return m_tree.root();
    }

  private:
    /**
     * @brief Keep nothing: no room is given
     * @return An empty span
     */
    std::span<std::byte> reserve(act::os::Clock::time_point /*time*/,
                                 std::uint8_t /*group*/,
                                 std::uint8_t /*channels*/) override
    {
        return {};
    }

    /** @brief Ignore the samples lost */
    void countLost(std::uint32_t /*samples*/) override
    {
    }

  private:
    diag::Logger m_logger;  ///< Of the tree
    act::os::Mutex m_mutex; ///< The lock of the tree
    TelemetryTree m_tree;   ///< Last: it uses the two above
};

} // namespace quadrille::telemetry
