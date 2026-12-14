#include "i2c/services/i2c_bus_port.hpp"

#include "i2c/models/i2c_transfer.hpp"
#include "i2c/services/abs_i2c_bus.hpp"
#include "i2c/services/abs_i2c_listener.hpp"
#include "i2c/services/shared_i2c_bus.hpp"

namespace quadrille::i2c
{

I2cBusPort::I2cBusPort(SharedI2cBus &shared)
    : m_shared(shared),
      m_index(shared.attach())
{
}

AbsI2cBus::StartResult I2cBusPort::start(const I2cTransfer &transfer, AbsI2cListener &listener)
{
    if (!m_index)
    {
        return StartResult::BUSY;
    }
    return m_shared.start(*m_index, transfer, listener);
}

void I2cBusPort::abort()
{
    if (m_index)
    {
        m_shared.abort(*m_index);
    }
}

AbsI2cBus::RecoverResult I2cBusPort::recover()
{
    if (!m_index)
    {
        return RecoverResult::OK;
    }
    return m_shared.recover(*m_index);
}

} // namespace quadrille::i2c
