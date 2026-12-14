#pragma once

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/shared_i2c_bus.hpp"

#include <cstddef>
#include <optional>

namespace quadrille::i2c
{

class AbsI2cListener;

/**
 * @brief A bus of its own for one user of a shared bus: what it starts goes through the arbiter
 *
 * The first port made goes first when several transfers wait. Made at start-up, never destroyed.
 * A port made past SharedI2cBus::MAX_PORTS has no turn: start() answers BUSY, abort() does
 * nothing, recover() answers OK and does nothing.
 */
class I2cBusPort final : public AbsI2cBus
{
  public:
    /**
     * @brief Constructor: takes the next turn of the arbiter
     * @param shared The arbiter of the bus
     */
    explicit I2cBusPort(SharedI2cBus &shared);

    /** @brief Never destroyed: lives as long as the program */
    ~I2cBusPort() override = default;

    I2cBusPort(const I2cBusPort &) = delete;
    I2cBusPort(I2cBusPort &&) = delete;
    I2cBusPort &operator=(const I2cBusPort &) = delete;
    I2cBusPort &operator=(I2cBusPort &&) = delete;

  public:
    /**
     * @brief Start a transfer: at once if the bus is free, else when the transfers of the other
     *        ports before it are done
     * @param transfer What to write and to read; its spans live until the end is told
     * @param listener Called once when the transfer ends
     * @return OK if the transfer runs or waits for its turn; BUSY while the transfer of this port
     *         runs or waits, or for a port past the maximum
     * @note Never waits; from a task or an interrupt, as the bus below it.
     * @note A start that the bus refuses on a free bus answers BUSY. A waiting transfer that the
     *       bus refuses at its turn ends with BUS_ERROR without running, told from the context
     *       that freed the bus: an interrupt, or a task (abort(), recover() or start()). Neither
     *       happens over I2c1Bus, which never refuses a start on a free bus.
     */
    [[nodiscard]] StartResult start(const I2cTransfer &transfer, AbsI2cListener &listener) override;

    /**
     * @brief End the transfer of this port: dropped if it waits, aborted if it runs
     * @note Once it returns, the listener is not called for that transfer; the transfer of
     *       another port is never touched. From a task only.
     */
    void abort() override;

    /**
     * @brief Free a bus that a device holds, after the end of the transfer of this port
     * @return The result of the bus: OK if it is free, STUCK if SDA is still low; OK with nothing
     *         done while the bus serves another port
     * @note From a task, as the bus below it.
     */
    [[nodiscard]] RecoverResult recover() override;

  private:
    /** @brief The arbiter of the bus */
    SharedI2cBus &m_shared;

    /** @brief The turn of this port; empty for a port made past the maximum */
    std::optional<std::size_t> m_index;
};

} // namespace quadrille::i2c
