#include "i2c_bus.h"

#define I2C_TIMEOUT_LOOPS (200000U)

bool I2C_Write(I2C_Regs *inst, uint8_t address, const uint8_t *data, size_t length)
{
    uint32_t timeout = I2C_TIMEOUT_LOOPS;
    if ((data == NULL) || (length == 0U) || (length > 8U)) return false;
    while (((DL_I2C_getControllerStatus(inst) & DL_I2C_CONTROLLER_STATUS_IDLE) == 0U) &&
           (--timeout != 0U)) {}
    if (timeout == 0U) return false;
    /* 清除上一地址探测可能留下的 NACK/传输状态。 */
    DL_I2C_resetControllerTransfer(inst);
    DL_I2C_flushControllerTXFIFO(inst);
    DL_I2C_fillControllerTXFIFO(inst, data, (uint8_t)length);
    DL_I2C_startControllerTransfer(inst, address, DL_I2C_CONTROLLER_DIRECTION_TX,
                                   (uint16_t)length);
    /* 满足 I2C_ERR_13 的三个功能时钟等待要求。 */
    delay_cycles(12U);
    timeout = I2C_TIMEOUT_LOOPS;
    while (((DL_I2C_getControllerStatus(inst) & DL_I2C_CONTROLLER_STATUS_BUSY) != 0U) &&
           (--timeout != 0U)) {}
    if (timeout == 0U) return false;
    return ((DL_I2C_getControllerStatus(inst) & DL_I2C_CONTROLLER_STATUS_ERROR) == 0U);
}

bool I2C_Probe(I2C_Regs *inst, uint8_t address)
{
    uint8_t zero = 0x00U;
    return I2C_Write(inst, address, &zero, 1U);
}
