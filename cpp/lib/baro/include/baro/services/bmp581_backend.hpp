#pragma once

#include "baro/models/baro_measures.hpp"
#include "baro/services/abs_baro_backend.hpp"
#include "baro/services/abs_baro_backend_listener.hpp"
#include "baro/types/step_result.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/types/transfer_result.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::baro
{

/**
 * @brief The backend of the BMP581, at 0x47 or, with its jumper, at 0x46, over an I2C bus
 * @note The raw bytes are kept by the interrupt of the end of each transfer; measures() converts
 *       them in the task. No allocation.
 */
class Bmp581Backend : public AbsBaroBackend, private i2c::AbsI2cListener
{
  public:
    /**
     * @brief Constructor
     * @param bus The I2C bus of the chip; must outlive the backend
     */
    explicit Bmp581Backend(i2c::AbsI2cBus &bus);

    /** @brief Nothing special */
    ~Bmp581Backend() override = default;

    Bmp581Backend(const Bmp581Backend &) = delete;
    Bmp581Backend(Bmp581Backend &&) = delete;
    Bmp581Backend &operator=(const Bmp581Backend &) = delete;
    Bmp581Backend &operator=(Bmp581Backend &&) = delete;

    /** @copydoc AbsBaroBackend::start */
    void start(AbsBaroBackendListener &listener) override;

    /** @copydoc AbsBaroBackend::probe
     *  @note The bus is recovered first, then CHIP_ID is read at 0x47, then at 0x46 when nothing
     *        answers at 0x47; it must be 0x50 or 0x51. Then STATUS must show the NVM ready and
     *        without error. A failure to recover is BUS_STUCK, at once.
     *  @note A chip whose STATUS fails is sent a soft reset, then the probe ends NOT_READY: a chip
     *        just powered shows its NVM not ready until a reset, after which the next probe finds
     *        it ready. */
    [[nodiscard]] StepResult probe() override;

    /** @copydoc AbsBaroBackend::configure
     *  @note Every register is written, whatever the chip holds, at the address of the last probe
     *        that ended OK. */
    [[nodiscard]] StepResult configure() override;

    /** @copydoc AbsBaroBackend::read
     *  @note The 6 bytes of the temperature and the pressure; NO_DATA, the bytes not kept, when
     *        one of them reads as a chip that has not measured. */
    [[nodiscard]] StepResult read() override;

    /** @copydoc AbsBaroBackend::abort */
    void abort() override;

    /** @copydoc AbsBaroBackend::measures */
    [[nodiscard]] BaroMeasures measures() const override;

    /**
     * @brief Get the address where the last probe that ended OK found the chip
     * @return The address; empty when no probe ended OK since the last probe started
     * @note From the task only.
     */
    [[nodiscard]] std::optional<std::uint8_t> address() const;

  private:
    static constexpr std::size_t SAMPLE_SIZE = 6; ///< Temperature XLSB to MSB, pressure XLSB to MSB

    /** @brief The step that runs */
    enum class Step : std::uint8_t
    {
        NONE,         ///< None
        PROBE_ID,     ///< The read of CHIP_ID, at an address to try
        PROBE_STATUS, ///< The read of STATUS, at the address where the chip answered
        PROBE_RESET,  ///< The write of a soft reset, to a chip not ready
        CONFIGURE,    ///< The writes of the registers, one transfer each
        READ          ///< The read of the sample
    };

    /** @brief From the interrupt of the end of a transfer: go on with the step that runs */
    void onTransferDone(i2c::TransferResult result) override;

    /** @brief Go on with the probe after the read of CHIP_ID */
    void probeIdDone(i2c::TransferResult result);

    /** @brief Go on with the probe after the read of STATUS */
    void probeStatusDone(i2c::TransferResult result);

    /** @brief End the probe after the write of the soft reset */
    void probeResetDone(i2c::TransferResult result);

    /** @brief Go on with the configure after the transfer that ended */
    void configureDone(i2c::TransferResult result);

    /** @brief Go on with the read after the transfer that ended */
    void readDone(i2c::TransferResult result);

    /** @brief Start the read of a register of the probe, a failure ends the step */
    void startProbeRead(std::uint8_t address, std::uint8_t reg, std::uint8_t &destination);

    /** @brief Start the write of an entry of the configure, a failure ends the step */
    void startEntry(std::size_t index);

    /** @brief End the step that runs */
    void finish(StepResult result);

  private:
    i2c::AbsI2cBus &m_bus;
    AbsBaroBackendListener *m_listener{nullptr};

    /** @brief Set by the task before the bus starts, read by the interrupt of its end */
    std::atomic<Step> m_step{Step::NONE};
    std::atomic<std::uint8_t> m_address{0};  ///< Where the last probe OK found the chip; 0: none
    std::uint8_t m_candidate{0};             ///< The address the probe tries
    std::size_t m_entry{0};                  ///< The entry of the configure that runs
    std::array<std::uint8_t, 2> m_command{}; ///< The bytes written by the transfer that runs
    std::uint8_t m_idRx{0};                  ///< CHIP_ID being read
    std::uint8_t m_statusRx{0};              ///< STATUS being read
    std::array<std::uint8_t, SAMPLE_SIZE> m_rx{};  ///< The sample being read
    std::array<std::uint8_t, SAMPLE_SIZE> m_raw{}; ///< The last sample read that held data
    bool m_valid{false};                           ///< Whether m_raw holds a sample
};

} // namespace quadrille::baro
