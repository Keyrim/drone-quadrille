#pragma once

#include "telemetry/linux/ground_row.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <map>
#include <vector>

namespace quadrille::telemetry
{

/**
 * @brief Holds the rows of a start and gives them back in order of time, once no row older than
 *        them is likely to come
 * @note A row is ready when it is a window older than the newest row ever added. Two rows of one
 *       time are one: the drone splits a row between two records when it does not fit, and the
 *       records may come in any order.
 */
class RowReorder
{
  public:
    /**
     * @brief Constructor
     * @param window How much older than the newest row a row waits to be ready; a time of the
     *               drone
     */
    explicit RowReorder(time::Duration window);

    /**
     * @brief Hold a row
     * @param row The row; merged with the row held of its time: the samples of both, `lost`
     *            added
     */
    void add(GroundRow row);

    /**
     * @brief Take the rows that are ready
     * @return The rows a window older than the newest one added, by time
     */
    [[nodiscard]] std::vector<GroundRow> takeReady();

    /**
     * @brief Take every row held
     * @return The rows, by time
     */
    [[nodiscard]] std::vector<GroundRow> takeAll();

  private:
    std::uint64_t m_windowUs;                 ///< The window, in microseconds
    std::int64_t m_newestUs{};                ///< The time of the newest row ever added
    bool m_hasNewest{false};                  ///< A row was added
    std::map<std::int64_t, GroundRow> m_rows; ///< The rows held, by time
};

} // namespace quadrille::telemetry
