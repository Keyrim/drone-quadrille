#pragma once

#include "diag/services/logger.hpp"
#include "esc/services/esc_manager.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>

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
 * apply() sends four stops.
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
     * @brief Check the settings; the motors stay cut
     * @note Called once, before the first apply().
     * @return false when the settings are not valid (isValid()), logged; else true
     */
    bool init() override;

    /**
     * @brief Send the thrusts wanted of the four motors to the ESC; never waits
     * @note From one thread, the control loop. Until init() has succeeded, it sends four stops,
     *       whatever release() said. A change of the cut that it sees is logged.
     * @param thrusts The share of the most that each motor gives, limited to 0 to 1; not looked
     *        at while the motors are cut. If one is not finite, the four motors are stopped
     * @return What EscManager::send() returns: OK, NOT_FINITE or FAILED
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
     * @brief End the cut: what the arming calls
     * @note From any thread; never waits. Between cut() and release(), the last one wins.
     */
    void release();

    /**
     * @brief Whether cut() holds, or nothing has released the cut of the start
     * @note From any thread. Before init() has succeeded, apply() sends stops even when false.
     * @return true while the motors are cut
     */
    [[nodiscard]] bool isCut() const;

  private:
    diag::Logger m_logger;
    esc::EscManager &m_esc;
    const MotorConfig m_config;

    /**
     * @brief The cut, written by any thread
     * @note Read and written in sequentially consistent order, so that all the threads see the
     *       calls of cut() and release() in one order, the one apply() follows; what it costs is
     *       nothing at the rate of the loop.
     */
    std::atomic<bool> m_isCut{true};
    bool m_isReady{false}; ///< init() succeeded
    bool m_wasCut{true};   ///< Whether the last apply() was cut, to log each change once
};

} // namespace quadrille::motor
