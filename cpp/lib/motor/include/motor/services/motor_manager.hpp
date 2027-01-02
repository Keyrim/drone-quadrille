#pragma once

#include "diag/services/logger.hpp"
#include "esc/services/esc_manager.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>
#include <cstdint>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::motor
{

/**
 * @brief The motors: the thrusts wanted of the four places turned into the commands of the ESC,
 *        and the motor cut
 *
 * The motors are cut from the start, and only release() ends a cut. While they are cut, each
 * apply() sends four stops. An apply() that the ESC answers SILENT cuts them.
 */
class MotorManager : public act::foundation::AbsManager
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the manager
     * @param esc What takes the commands, started before the first apply(); must outlive the
     *        manager
     * @param config The settings, copied; checked by init()
     */
    MotorManager(diag::DiagManager &diag, esc::EscManager &esc, const MotorConfig &config);

    /** @brief Nothing special */
    ~MotorManager() override = default;

    MotorManager(const MotorManager &) = delete;
    MotorManager(MotorManager &&) = delete;
    MotorManager &operator=(const MotorManager &) = delete;
    MotorManager &operator=(MotorManager &&) = delete;

  public:
    /**
     * @brief Cut the motors, and check the settings
     * @note Called once, before the first apply(). The motors are cut when it returns, whether it
     *       succeeds or not.
     * @return false when the settings are not valid (isValid()), logged; else true
     */
    bool init() override;

    /**
     * @brief Send the thrusts wanted of the four motors to the ESC; never waits
     * @note From one thread. Until init() has succeeded, it sends four stops,
     *       whatever release() said. After a silence of the commands, which EscManager::send()
     *       answers SILENT, the motors are cut, a release() made during the silence included.
     *       A change of the cut that it sees is logged.
     * @param thrusts The share of the most that each motor gives, limited to 0 to 1; not looked
     *        at while the motors are cut. If one is not finite, the four motors are stopped
     * @return What EscManager::send() returns: OK, NOT_FINITE, FAILED or SILENT
     */
    [[nodiscard]] esc::EscManager::SendResult apply(const MotorThrusts &thrusts);

    /**
     * @brief Cut the motors, until release()
     * @note From any thread; never waits, and sends nothing: the cut acts at the next apply().
     *       Each apply() that starts once cut() has returned sends four stops; one that runs
     *       while cut() returns may still send its thrusts.
     */
    void cut();

    /**
     * @brief End the cut
     * @note From any thread; never waits. Between cut() and release(), the last one wins. A
     *       release() made before init() is dropped by init(), which cuts.
     */
    void release();

    /**
     * @brief Whether a cut holds: that of cut(), of an apply() after a silence, or of the start or
     *        of init() that nothing has released
     * @note From any thread. Before init() has succeeded, apply() sends stops even when false.
     * @return true while the motors are cut
     */
    [[nodiscard]] bool isCut() const;

    /**
     * @brief Get how many times apply() has cut motors that were released, after a silence of the
     *        commands; the calls of cut() are not counted
     * @note From the thread of apply(). It tells a cut that isCut(), looked at between two turns,
     *       does not show: the one made in the very turn of a release.
     * @return The cuts since the start
     */
    [[nodiscard]] std::uint32_t ownCuts() const;

    /**
     * @brief The way that the motors turn, for what mixes the thrusts
     * @note From any thread; that of the settings, which never changes.
     * @return The way given to the constructor
     */
    [[nodiscard]] MotorSpin spin() const;

  private:
    diag::Logger m_logger;
    esc::EscManager &m_esc;
    const MotorConfig m_config;

    /**
     * @brief The cut, written by any thread
     * @note An apply() starts once cut() has returned when its thread has learnt it by a release
     *       and an acquire, as of a mutex: the cut then happens before its read, which gives the
     *       cut under any memory order. So the default one, sequentially consistent, is kept.
     */
    std::atomic<bool> m_isCut{true};
    bool m_isReady{false};      ///< init() succeeded
    bool m_wasCut{true};        ///< Whether the last apply() was cut, to log each change once
    std::uint32_t m_ownCuts{0}; ///< The cuts of released motors by apply()
};

} // namespace quadrille::motor
