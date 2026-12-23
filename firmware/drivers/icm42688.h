#ifndef ICM42688_H
#define ICM42688_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float temperature_c;
    float yaw_deg;
    float yaw_rate_dps;
    uint32_t sample_count;
} ImuData;

typedef enum {
    ICM42688_CAL_IDLE = 0,
    ICM42688_CAL_RUNNING,
    ICM42688_CAL_SUCCESS,
    ICM42688_CAL_FAILED
} Icm42688CalibrationStatus;

/**
************************************************************************
* @brief      初始化 ICM42688P
* @param      void
* @retval     true 表示 WHO_AM_I 和寄存器配置验证成功
* @details    配置陀螺仪 ±500 dps、加速度计 ±16 g 和 200 Hz 输出
************************************************************************
**/
bool ICM42688_Init(void);

/**
************************************************************************
* @brief      读取并处理一帧 ICM42688P 数据
* @param      data：用于接收物理量和航向结果的指针
* @retval     true 表示获得有效新样本，false 表示未就绪或样本无效
* @details    完成坐标变换、零偏扣除、低通、静止检测和航向积分
************************************************************************
**/
bool ICM42688_Read(ImuData *data);

/**
************************************************************************
* @brief      启动三轴陀螺仪静止校准
* @param      samples：需要接受的有效样本数量，最少 100
* @retval     true 表示任务已启动，false 表示参数、设备或任务状态无效
* @details    清空统计状态；实际采样和结果计算由 ICM42688_CalibrationService 完成
************************************************************************
**/
bool ICM42688_CalibrationStart(uint16_t samples);

/**
************************************************************************
* @brief      执行一次非阻塞陀螺仪校准采样
* @param      void
* @retval     void
* @details    调用者每 5 ms 调用一次；函数最多读取一个样本，不延时、不忙等
************************************************************************
**/
void ICM42688_CalibrationService(void);

/**
************************************************************************
* @brief      查询陀螺仪校准状态
* @param      void
* @retval     当前校准状态
* @details    成功或失败状态会保持到下一次调用 ICM42688_CalibrationStart
************************************************************************
**/
Icm42688CalibrationStatus ICM42688_CalibrationGetStatus(void);

/**
************************************************************************
* @brief      查询 ICM42688P 是否初始化成功
* @param      void
* @retval     true 表示设备存在，false 表示初始化失败
* @details    返回最近一次初始化保存的设备状态
************************************************************************
**/
bool ICM42688_IsPresent(void);

/**
************************************************************************
* @brief      查询 IMU 当前是否被判定为静止
* @param      void
* @retval     true 表示连续样本满足静止条件
* @details    静止时驱动会缓慢跟踪零偏并将输出角速度置零
************************************************************************
**/
bool ICM42688_IsStationary(void);

/**
************************************************************************
* @brief      获取最近读取的 WHO_AM_I 值
* @param      void
* @retval     ICM42688P 身份寄存器值，正常为 0x47
* @details    用于自检页面和通信故障诊断
************************************************************************
**/
uint8_t ICM42688_WhoAmI(void);

/**
************************************************************************
* @brief      获取累计无效 IMU 样本数量
* @param      void
* @retval     上电以来被物理范围检查拒绝的样本数
* @details    用于诊断 SPI 毛刺、异常跳变或量程错误
************************************************************************
**/
uint32_t ICM42688_InvalidSamples(void);

#endif
