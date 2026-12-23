#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ti_msp_dl_config.h"

/**
************************************************************************
* @brief      通过指定 I2C 控制器发送一段短数据
* @param      inst：TI DriverLib I2C 控制器实例
* @param      address：7 位从机地址
* @param      data：待发送数据
* @param      length：发送长度，范围 1 到 8 字节
* @retval     true 表示传输完成且无错误，false 表示参数或超时错误
* @details    当前仅供设备驱动层内部复用，不应由应用层直接调用
************************************************************************
**/
bool I2C_Write(I2C_Regs *inst, uint8_t address, const uint8_t *data, size_t length);

/**
************************************************************************
* @brief      探测指定 I2C 地址是否应答
* @param      inst：TI DriverLib I2C 控制器实例
* @param      address：待探测的 7 位从机地址
* @retval     true 表示收到正常应答，false 表示未应答或总线错误
* @details    通过发送一个零字节完成简单地址探测
************************************************************************
**/
bool I2C_Probe(I2C_Regs *inst, uint8_t address);

#endif
