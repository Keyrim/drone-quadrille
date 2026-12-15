#pragma once

#include <cstdint>

namespace quadrille::imu
{

class AbsDataReadyListener;

/** @brief The pin on which an IMU tells that it has a sample ready */
class AbsDataReadyPin
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,    ///< The data ready is told to the listener
        FAILED ///< The pin could not be set up
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsDataReadyPin() = default;

  public:
    /**
     * @brief Start telling the data ready
     * @param listener Called, from an interrupt, at each data ready from now on; must outlive the
     *        pin
     * @return OK if the data ready is told, else FAILED
     */
    [[nodiscard]] virtual StartResult start(AbsDataReadyListener &listener) = 0;
};

} // namespace quadrille::imu
