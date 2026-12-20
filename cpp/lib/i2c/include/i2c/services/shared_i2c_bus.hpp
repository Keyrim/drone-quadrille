#pragma once

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <act_os/critical_section.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::i2c
{

class I2cBusPort;

/**
 * @brief The arbiter of an I2C bus that several users share: one transfer runs at a time, the
 *        others of the other ports wait for their turn, the first port made first
 *
 * Each user talks to the bus through its own I2cBusPort. A transfer started while another runs is
 * kept, and started from the end of the one that runs, so that a start never answers BUSY because
 * of another port. A port has one transfer at a time, running or waiting. When the transfer that
 * runs ends, its listener runs first, and may start the next transfer of its port, which then goes
 * before those that wait.
 * @note The state is changed inside the critical section only. The bus is started inside it, so
 *       that the abort of a port never comes between the hold of the bus and the start of its
 *       transfer: start() of the bus must neither take this section nor call the OS, and may take
 *       a section of its own. abort() and recover() of the bus, and every listener, are called
 *       outside it. Made at start-up, never destroyed; the bus and the section outlive it.
 */
class SharedI2cBus final : private AbsI2cListener
{
  public:
    /** @brief The number of ports that may be made */
    static constexpr std::size_t MAX_PORTS = 4;

  public:
    /**
     * @brief Constructor
     * @param bus The bus that is shared
     * @param guard The critical section that holds off every user of the bus: on a board, the
     *        interrupts of the bus, the switch of tasks and any interrupt that may call the OS.
     *        Its own, never one that the bus takes.
     */
    SharedI2cBus(AbsI2cBus &bus, act::os::CriticalSection &guard);

    /** @brief Never destroyed: lives as long as the program */
    ~SharedI2cBus() = default;

    SharedI2cBus(const SharedI2cBus &) = delete;
    SharedI2cBus(SharedI2cBus &&) = delete;
    SharedI2cBus &operator=(const SharedI2cBus &) = delete;
    SharedI2cBus &operator=(SharedI2cBus &&) = delete;

  private:
    friend class I2cBusPort;

    /** @brief Who holds the bus */
    enum class Holder : std::uint8_t
    {
        NONE,      ///< Nobody: a transfer may start
        TRANSFER,  ///< A transfer of a port runs
        ABORTING,  ///< The transfer of a port is being aborted: an end told meanwhile is dropped
        RECOVERING ///< A port recovers the bus
    };

    /** @brief What a port asked: its transfer, who to tell, and whether it waits for its turn */
    struct Slot
    {
        I2cTransfer transfer{};            ///< What the port asked
        AbsI2cListener *listener{nullptr}; ///< Called at the end of the transfer
        bool waits{false};                 ///< The transfer was asked, and is not started yet
    };

  private:
    /**
     * @brief Give the next index to a port
     * @return The index; empty once MAX_PORTS ports are made
     */
    [[nodiscard]] std::optional<std::size_t> attach();

    /**
     * @brief Start the transfer of a port, now if the bus is free, else when it is the turn of
     *        the port
     * @param port The index of the port
     * @param transfer What to write and to read; its spans live until the end is told
     * @param listener Called once when the transfer ends
     * @return OK if it runs or waits; BUSY if the port has a transfer already, or when the bus
     *         refused it with nothing running
     */
    [[nodiscard]] AbsI2cBus::StartResult start(std::size_t port,
                                               const I2cTransfer &transfer,
                                               AbsI2cListener &listener);

    /**
     * @brief End the transfer of a port: dropped if it waits, aborted on the bus if it runs; the
     *        transfer of another port is never touched
     * @param port The index of the port
     */
    void abort(std::size_t port);

    /**
     * @brief Free the bus for a port: its own transfer ended first, its listener never called
     * @param port The index of the port
     * @return The result of the bus; OK with nothing done while the bus serves another port
     */
    [[nodiscard]] AbsI2cBus::RecoverResult recover(std::size_t port);

    /**
     * @brief The end of the transfer that runs, from the interrupt of the bus: told to the
     *        listener of its port, then the next transfer that waits starts
     * @param result How the transfer ended
     */
    void onTransferDone(TransferResult result) override;

    /**
     * @brief Start the first transfer that waits, while the bus is free and one waits; one that
     *        the bus refuses ends with BUS_ERROR
     * @note A start that the bus refuses on a free bus answers BUSY. A waiting transfer that the
     *       bus refuses at its turn ends with BUS_ERROR without running, told from the context
     *       that freed the bus: an interrupt, or a task (abort(), recover() or start()). Neither
     *       happens over I2c1Bus, which never refuses a start on a free bus.
     */
    void startWaiting();

  private:
    /** @brief The bus that is shared */
    AbsI2cBus &m_bus;

    /** @brief The critical section that guards the state below */
    act::os::CriticalSection &m_guard;

    /** @brief Who holds the bus; guarded */
    Holder m_holder{Holder::NONE};

    /** @brief The port that holds the bus, when m_holder is not NONE; guarded */
    std::size_t m_holderPort{0};

    /** @brief The ports made so far */
    std::size_t m_ports{0};

    /** @brief What each port asked, by index; guarded */
    std::array<Slot, MAX_PORTS> m_slots{};
};

} // namespace quadrille::i2c
