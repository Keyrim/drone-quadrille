#pragma once

#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"
#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_data_ready_listener.hpp"
#include "imu/services/abs_data_ready_pin.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/types/step_result.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::imu
{

/**
 * @brief The backend of the GY-86: its MPU-6050 at 0x68 and, behind the bypass of the MPU-6050,
 *        its HMC5883L at 0x1E, over an I2C bus and the data ready pin of the MPU-6050
 * @note The raw bytes are kept by the interrupt of the end of each transfer; measures() and
 *       magneticField() convert them in the task. No allocation.
 */
class Gy86Backend : public AbsImuBackend, private i2c::AbsI2cListener, private AbsDataReadyListener
{
  public:
    /** @brief The reads from a turn of the compass to the next: at 1 kHz, 71.4 Hz, under the 75 Hz
     *         at which the compass measures, so that a measure is not read twice */
    static constexpr std::uint32_t COMPASS_EVERY = 14;

    /** @brief The first turn of the compass, in reads after a configure: at 1 kHz, 42 ms, past the
     *         two periods of the compass, 26.7 ms, before which it holds no measure */
    static constexpr std::uint32_t COMPASS_FIRST_READ = 3 * COMPASS_EVERY;

  public:
    /**
     * @brief Constructor
     * @param bus The I2C bus of the chips; must outlive the backend
     * @param dataReady The pin of the data ready of the MPU-6050; must outlive the backend
     */
    Gy86Backend(i2c::AbsI2cBus &bus, AbsDataReadyPin &dataReady);

    /** @brief Nothing special */
    ~Gy86Backend() override = default;

    Gy86Backend(const Gy86Backend &) = delete;
    Gy86Backend(Gy86Backend &&) = delete;
    Gy86Backend &operator=(const Gy86Backend &) = delete;
    Gy86Backend &operator=(Gy86Backend &&) = delete;

    /** @copydoc AbsImuBackend::start
     *  @note Starts the pin; NO_DATA_READY when it does not start. */
    [[nodiscard]] StartResult start(AbsImuBackendListener &listener) override;

    /** @copydoc AbsImuBackend::probe
     *  @note The bus is recovered first, then WHO_AM_I is read, which must be 0x68. */
    [[nodiscard]] StepResult probe() override;

    /** @copydoc AbsImuBackend::configure
     *  @note Every register is written, whatever the chips hold. */
    [[nodiscard]] StepResult configure() override;

    /** @copydoc AbsImuBackend::read
     *  @note The 14 bytes of the MPU-6050, then the compass at its turns, COMPASS_FIRST_READ then
     *        every COMPASS_EVERY, when the last configure left it ready; a compass that failed to
     *        configure is not read until the next configure. */
    [[nodiscard]] StepResult read() override;

    /** @copydoc AbsImuBackend::abort */
    void abort() override;

    /** @copydoc AbsImuBackend::measures */
    [[nodiscard]] ImuMeasures measures() const override;

    /** @copydoc AbsImuBackend::isCompassTurn */
    [[nodiscard]] bool isCompassTurn() const override;

    /** @copydoc AbsImuBackend::magneticField */
    [[nodiscard]] std::optional<Vector3> magneticField() const override;

    /** @copydoc AbsImuBackend::compassResult
     *  @note A failure of the configure is kept until the next configure. */
    [[nodiscard]] StepResult compassResult() const override;

  private:
    static constexpr std::size_t MPU_SAMPLE_SIZE = 14; ///< Acceleration, temperature, angular rate
    static constexpr std::size_t COMPASS_SAMPLE_SIZE = 6; ///< The field X, Z, Y
    static constexpr std::size_t IDENTITY_SIZE = 3;       ///< The identity of the HMC5883L

    /** @brief The step that runs */
    enum class Step : std::uint8_t
    {
        NONE,      ///< None
        PROBE,     ///< The read of WHO_AM_I
        CONFIGURE, ///< The writes of the registers, one transfer each
        READ,      ///< The read of the MPU-6050
        COMPASS    ///< The read of the HMC5883L, chained after the one of the MPU-6050
    };

    /** @brief From the interrupt of the end of a transfer: go on with the step that runs */
    void onTransferDone(i2c::TransferResult result) override;

    /** @brief From the interrupt of the pin: pass it on */
    void onDataReady() override;

    /** @brief Go on with the configure after the transfer that ended */
    void configureNext(i2c::TransferResult result);

    /** @brief Start the transfer of an entry of the configure, a failure ends the step */
    void startEntry(std::size_t index);

    /** @brief Start the read of the compass; a bus that refuses it fails the compass, not the step:
     *         the step ends OK, with the sample of the MPU-6050 kept */
    void startCompass();

    /** @brief End the step that runs */
    void finish(StepResult result);

  private:
    i2c::AbsI2cBus &m_bus;
    AbsDataReadyPin &m_dataReady;
    AbsImuBackendListener *m_listener{nullptr};

    /** @brief Set by the task before the bus starts, read by the interrupt of its end */
    std::atomic<Step> m_step{Step::NONE};
    std::size_t m_entry{0};                  ///< The entry of the configure that runs
    std::uint32_t m_readCount{0};            ///< The reads that ended OK since the configure
    std::array<std::uint8_t, 2> m_command{}; ///< The bytes written by the transfer that runs
    std::array<std::uint8_t, MPU_SAMPLE_SIZE> m_mpuRx{};         ///< The MPU-6050 being read
    std::array<std::uint8_t, COMPASS_SAMPLE_SIZE> m_compassRx{}; ///< The HMC5883L being read
    std::array<std::uint8_t, IDENTITY_SIZE>
        m_identityRx{}; ///< The identity of the HMC5883L being read
    std::array<std::uint8_t, MPU_SAMPLE_SIZE>
        m_mpuRaw{}; ///< The last read of the MPU-6050 that ended OK
    std::array<std::uint8_t, COMPASS_SAMPLE_SIZE>
        m_compassRaw{};              ///< The last read of the HMC5883L that ended OK
    bool m_compassConfigured{false}; ///< Whether the last configure left the compass ready
    bool m_compassValid{false};      ///< Whether m_compassRaw holds a read
    std::atomic<StepResult> m_compassResult{
        StepResult::OK}; ///< How the last try of the compass ended
};

} // namespace quadrille::imu
