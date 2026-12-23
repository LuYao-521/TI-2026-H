#include "icm42688.h"
#include "board_config.h"
#include "timebase.h"
#include "ti_msp_dl_config.h"

#include <math.h>

#define REG_DEVICE_CONFIG    (0x11U)
#define REG_TEMP_DATA1       (0x1DU)
#define REG_INT_STATUS       (0x2DU)
#define REG_PWR_MGMT0        (0x4EU)
#define REG_GYRO_CONFIG0     (0x4FU)
#define REG_ACCEL_CONFIG0    (0x50U)
#define REG_WHO_AM_I         (0x75U)
#define SPI_READ             (0x80U)
#define INT_STATUS_DATA_RDY  (0x08U)

#define GYRO_LSB_PER_DPS     (65.5f)  /* +/-500 dps */
#define ACCEL_LSB_PER_G      (2048.0f) /* +/-16 g */
#define CAL_BLOCKS           (10U)
#define CAL_STD_LIMIT_DPS    (0.12f)
#define CAL_GYRO_LIMIT_DPS   (5.0f)
#define RAW_JUMP_LIMIT_DPS   (300.0f)
#define STATIONARY_GYRO_DPS  (0.50f)
#define STATIONARY_SAMPLES   (100U)
#define BIAS_TRACK_ALPHA     (0.0005f)
#define FILTER_ALPHA         (0.557f) /* about 20 Hz at 100 Hz sampling */
#define DEG_TO_RAD           (0.01745329251994329577f)

typedef struct {
    float ax, ay, az;
    float gx, gy, gz;
    float temperature_c;
} RawImu;

static bool g_present;
static uint8_t g_who;
static float g_bias_x, g_bias_y, g_bias_z;
static float g_cal_temperature_c;
static float g_q0, g_q1, g_q2, g_q3;
static float g_yaw;
static float g_filter_x, g_filter_y, g_filter_z;
static bool g_filter_ready;
static RawImu g_previous_raw;
static bool g_previous_valid;
static uint16_t g_stationary_count;
static bool g_stationary;
static uint32_t g_last_us;
static uint32_t g_invalid_samples;

typedef struct {
    Icm42688CalibrationStatus status;
    uint16_t samples;
    uint16_t block_size;
    uint16_t accepted;
    uint32_t attempts;
    float block_x[CAL_BLOCKS];
    float block_y[CAL_BLOCKS];
    float block_z[CAL_BLOCKS];
    float sx, sy, sz;
    float sx2, sy2, sz2;
    float sax, say, saz, st;
} CalibrationContext;

static CalibrationContext g_calibration;

/**
************************************************************************
* @brief      通过 SPI 全双工交换一个字节
* @param      value：需要发送的字节
* @retval     同一传输期间接收到的字节
* @details    使用 DriverLib 阻塞式 8 位收发，仅供 ICM42688P 短事务使用
************************************************************************
**/
static uint8_t transfer(uint8_t value)
{
    DL_SPI_transmitDataBlocking8(IMU_SPI_INST, value);
    return DL_SPI_receiveDataBlocking8(IMU_SPI_INST);
}

/**
************************************************************************
* @brief      控制 ICM42688P 片选
* @param      selected：true 拉低 CS，false 拉高 CS
* @retval     void
* @details    将模块内部选中语义转换为硬件低有效片选电平
************************************************************************
**/
static void select_imu(bool selected)
{
    if (selected) DL_GPIO_clearPins(GPIO_MISC_IMU_CS_PORT, GPIO_MISC_IMU_CS_PIN);
    else DL_GPIO_setPins(GPIO_MISC_IMU_CS_PORT, GPIO_MISC_IMU_CS_PIN);
}

/**
************************************************************************
* @brief      写入一个 ICM42688P 寄存器
* @param      reg：寄存器地址
* @param      value：待写入数值
* @retval     void
* @details    自动控制片选并等待 SPI 总线空闲
************************************************************************
**/
static void write_reg(uint8_t reg, uint8_t value)
{
    select_imu(true);
    (void)transfer((uint8_t)(reg & 0x7FU));
    (void)transfer(value);
    while (DL_SPI_isBusy(IMU_SPI_INST)) {}
    select_imu(false);
}

/**
************************************************************************
* @brief      连续读取 ICM42688P 寄存器
* @param      reg：起始寄存器地址
* @param      data：接收缓冲区
* @param      length：读取字节数
* @retval     void
* @details    自动设置 SPI 读标志、控制片选并按地址递增读取
************************************************************************
**/
static void read_regs(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t i;
    select_imu(true);
    (void)transfer((uint8_t)(reg | SPI_READ));
    for (i = 0U; i < length; i++) data[i] = transfer(0x00U);
    while (DL_SPI_isBusy(IMU_SPI_INST)) {}
    select_imu(false);
}

/**
************************************************************************
* @brief      将两个大端字节转换为有符号 16 位数
* @param      p：指向高字节的指针
* @retval     合成后的 int16_t 数值
* @details    ICM42688P 温度、加速度和角速度原始数据均使用该格式
************************************************************************
**/
static int16_t s16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/**
************************************************************************
* @brief      查询 ICM42688P 是否产生新数据
* @param      void
* @retval     true 表示 DATA_RDY 置位，false 表示暂无新样本
* @details    读取 INT_STATUS 寄存器进行判断
************************************************************************
**/
static bool data_ready(void)
{
    uint8_t status;
    read_regs(REG_INT_STATUS, &status, 1U);
    return (status & INT_STATUS_DATA_RDY) != 0U;
}

/**
************************************************************************
* @brief      检查一帧物理量是否满足有效范围
* @param      r：待检查的原始物理量
* @retval     true 表示温度、量程和相邻跳变均合理
* @details    拒绝越界温度、超过量程和单帧异常跳变
************************************************************************
**/
static bool raw_is_valid(const RawImu *r)
{
    if (r->temperature_c < -40.0f || r->temperature_c > 85.0f) return false;
    if (fabsf(r->gx) > 510.0f || fabsf(r->gy) > 510.0f || fabsf(r->gz) > 510.0f) return false;
    if (g_previous_valid) {
        if (fabsf(r->gx - g_previous_raw.gx) > RAW_JUMP_LIMIT_DPS ||
            fabsf(r->gy - g_previous_raw.gy) > RAW_JUMP_LIMIT_DPS ||
            fabsf(r->gz - g_previous_raw.gz) > RAW_JUMP_LIMIT_DPS) return false;
    }
    return true;
}

/**
************************************************************************
* @brief      读取并转换一帧 ICM42688P 原始数据
* @param      sample：用于接收板体坐标物理量的指针
* @retval     true 表示得到有效新样本，false 表示未就绪或数据异常
* @details    完成寄存器解包、量程换算和传感器到车体坐标映射
************************************************************************
**/
static bool read_raw(RawImu *sample)
{
    uint8_t raw[14];
    int16_t ax, ay, az, gx, gy, gz, temp;
    RawImu r;
    if (!g_present || sample == NULL || !data_ready()) return false;
    read_regs(REG_TEMP_DATA1, raw, sizeof(raw));
    temp = s16(&raw[0]); ax = s16(&raw[2]); ay = s16(&raw[4]); az = s16(&raw[6]);
    gx = s16(&raw[8]); gy = s16(&raw[10]); gz = s16(&raw[12]);

    /* Board coordinates: +X forward, +Y left, +Z up. */
    r.ax = -(float)ay / ACCEL_LSB_PER_G;
    r.ay = (float)ax / ACCEL_LSB_PER_G;
    r.az = (float)az / ACCEL_LSB_PER_G;
    r.gx = -(float)gy / GYRO_LSB_PER_DPS;
    r.gy = (float)gx / GYRO_LSB_PER_DPS;
    r.gz = (float)gz / GYRO_LSB_PER_DPS;
    r.temperature_c = ((float)temp / 132.48f) + 25.0f;

    if (!raw_is_valid(&r)) {
        g_invalid_samples++;
        g_previous_valid = false;
        return false;
    }
    g_previous_raw = r;
    g_previous_valid = true;
    *sample = r;
    return true;
}

/**
************************************************************************
* @brief      对固定 10 元素浮点数组进行升序插入排序
* @param      values：包含 CAL_BLOCKS 个元素的数组
* @retval     void
* @details    仅用于陀螺仪分块均值的稳健中值计算
************************************************************************
**/
static void sort10(float *values)
{
    uint8_t i;
    for (i = 1U; i < CAL_BLOCKS; i++) {
        float value = values[i];
        uint8_t j = i;
        while (j > 0U && values[j - 1U] > value) {
            values[j] = values[j - 1U];
            j--;
        }
        values[j] = value;
    }
}

/**
************************************************************************
* @brief      计算固定 10 元素数组的中值
* @param      values：包含 CAL_BLOCKS 个元素的可修改数组
* @retval     排序后中间两个元素的平均值
* @details    调用会改变输入数组顺序
************************************************************************
**/
static float median10(float *values)
{
    sort10(values);
    return 0.5f * (values[4] + values[5]);
}

/**
************************************************************************
* @brief      根据静止重力方向重置姿态四元数
* @param      ax：车体 X 轴平均加速度，单位 g
* @param      ay：车体 Y 轴平均加速度，单位 g
* @param      az：车体 Z 轴平均加速度，单位 g
* @retval     void
* @details    初始化横滚和俯仰，同时把独立积分航向角清零
************************************************************************
**/
static void reset_attitude(float ax, float ay, float az)
{
    float gx = -ax;
    float gy = -ay;
    float gz = -az;
    float norm = sqrtf(gx * gx + gy * gy + gz * gz);
    float roll = 0.0f;
    float pitch = 0.0f;
    float cr, sr, cp, sp;
    if (norm > 0.5f) {
        gx /= norm; gy /= norm; gz /= norm;
        roll = atan2f(gy, gz);
        pitch = atan2f(-gx, sqrtf(gy * gy + gz * gz));
    }
    cr = cosf(roll * 0.5f); sr = sinf(roll * 0.5f);
    cp = cosf(pitch * 0.5f); sp = sinf(pitch * 0.5f);
    g_q0 = cr * cp;
    g_q1 = sr * cp;
    g_q2 = cr * sp;
    g_q3 = -sr * sp;
    g_yaw = 0.0f;
}

/**
************************************************************************
* @brief      计算车体角速度在世界竖直轴上的投影
* @param      gx_dps：车体 X 轴角速度，单位 deg/s
* @param      gy_dps：车体 Y 轴角速度，单位 deg/s
* @param      gz_dps：车体 Z 轴角速度，单位 deg/s
* @retval     世界竖直轴航向角速度，单位 deg/s
* @details    使用当前四元数消除车体倾斜对航向角速度的影响
************************************************************************
**/
static float vertical_yaw_rate(float gx_dps, float gy_dps, float gz_dps)
{
    /* World vertical expressed in body coordinates; independent of quaternion yaw. */
    float vx = 2.0f * (g_q1 * g_q3 - g_q0 * g_q2);
    float vy = 2.0f * (g_q0 * g_q1 + g_q2 * g_q3);
    float vz = g_q0 * g_q0 - g_q1 * g_q1 - g_q2 * g_q2 + g_q3 * g_q3;
    return vx * gx_dps + vy * gy_dps + vz * gz_dps;
}

/**
************************************************************************
* @brief      用陀螺仪和重力方向更新姿态四元数
* @param      gx_dps：车体 X 轴角速度，单位 deg/s
* @param      gy_dps：车体 Y 轴角速度，单位 deg/s
* @param      gz_dps：车体 Z 轴角速度，单位 deg/s
* @param      ax：车体 X 轴加速度，单位 g
* @param      ay：车体 Y 轴加速度，单位 g
* @param      az：车体 Z 轴加速度，单位 g
* @param      dt：积分周期，单位 s
* @retval     void
* @details    仅在加速度模长接近 1 g 时使用重力反馈修正横滚和俯仰
************************************************************************
**/
static void update_attitude(float gx_dps, float gy_dps, float gz_dps,
                            float ax, float ay, float az, float dt)
{
    float gx = gx_dps * DEG_TO_RAD;
    float gy = gy_dps * DEG_TO_RAD;
    float gz = gz_dps * DEG_TO_RAD;
    float mx = -ax, my = -ay, mz = -az;
    float norm = sqrtf(mx * mx + my * my + mz * mz);
    float q0 = g_q0, q1 = g_q1, q2 = g_q2, q3 = g_q3;
    float qdot0, qdot1, qdot2, qdot3;

    if (norm > 0.90f && norm < 1.10f) {
        float vx, vy, vz, ex, ey, ez;
        mx /= norm; my /= norm; mz /= norm;
        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        ex = my * vz - mz * vy;
        ey = mz * vx - mx * vz;
        ez = mx * vy - my * vx;
        gx += 2.0f * ex;
        gy += 2.0f * ey;
        gz += 2.0f * ez;
    }

    qdot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qdot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    qdot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    qdot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);
    q0 += qdot0 * dt; q1 += qdot1 * dt; q2 += qdot2 * dt; q3 += qdot3 * dt;
    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm > 0.0f) {
        g_q0 = q0 / norm; g_q1 = q1 / norm; g_q2 = q2 / norm; g_q3 = q3 / norm;
    }
}

bool ICM42688_Init(void)
{
    uint8_t config;
    select_imu(false);
    Timebase_DelayMs(10U);
    read_regs(REG_WHO_AM_I, &g_who, 1U);
    if (g_who != BOARD_IMU_WHO_AM_I) { g_present = false; return false; }
    write_reg(REG_DEVICE_CONFIG, 0x01U);
    Timebase_DelayMs(2U);
    read_regs(REG_WHO_AM_I, &g_who, 1U);
    if (g_who != BOARD_IMU_WHO_AM_I) { g_present = false; return false; }

    /* Gyro +/-500 dps at 200 Hz; accel +/-16 g at 200 Hz; low-noise mode. */
    write_reg(REG_GYRO_CONFIG0, 0x47U);
    write_reg(REG_ACCEL_CONFIG0, 0x07U);
    write_reg(REG_PWR_MGMT0, 0x0FU);
    Timebase_DelayMs(50U);
    read_regs(REG_GYRO_CONFIG0, &config, 1U);
    if (config != 0x47U) { g_present = false; return false; }

    g_present = true;
    g_calibration = (CalibrationContext){0};
    g_bias_x = g_bias_y = g_bias_z = 0.0f;
    g_cal_temperature_c = 25.0f;
    g_invalid_samples = 0U;
    g_previous_valid = false;
    g_filter_ready = false;
    g_stationary_count = 0U;
    g_stationary = false;
    g_q0 = 1.0f; g_q1 = g_q2 = g_q3 = 0.0f;
    g_yaw = 0.0f;
    g_last_us = Timebase_Micros();
    return true;
}

bool ICM42688_Read(ImuData *data)
{
    RawImu raw;
    float gx, gy, gz, accel_norm2, yaw_rate;
    uint32_t now;
    float dt;
    if (data == NULL || !read_raw(&raw)) return false;

    /* Temperature coefficients remain zero until a wide-temperature calibration is collected. */
    (void)g_cal_temperature_c;
    gx = raw.gx - g_bias_x;
    gy = raw.gy - g_bias_y;
    gz = raw.gz - g_bias_z;
    accel_norm2 = raw.ax * raw.ax + raw.ay * raw.ay + raw.az * raw.az;
    if (fabsf(gx) < STATIONARY_GYRO_DPS && fabsf(gy) < STATIONARY_GYRO_DPS &&
        fabsf(gz) < STATIONARY_GYRO_DPS && accel_norm2 > 0.9409f && accel_norm2 < 1.0609f) {
        if (g_stationary_count < STATIONARY_SAMPLES) g_stationary_count++;
    } else {
        g_stationary_count = 0U;
        g_stationary = false;
    }
    if (g_stationary_count >= STATIONARY_SAMPLES) {
        g_stationary = true;
        g_bias_x += BIAS_TRACK_ALPHA * (raw.gx - g_bias_x);
        g_bias_y += BIAS_TRACK_ALPHA * (raw.gy - g_bias_y);
        g_bias_z += BIAS_TRACK_ALPHA * (raw.gz - g_bias_z);
        gx = gy = gz = 0.0f;
    }

    if (!g_filter_ready) {
        g_filter_x = gx; g_filter_y = gy; g_filter_z = gz;
        g_filter_ready = true;
    } else {
        g_filter_x += FILTER_ALPHA * (gx - g_filter_x);
        g_filter_y += FILTER_ALPHA * (gy - g_filter_y);
        g_filter_z += FILTER_ALPHA * (gz - g_filter_z);
    }
    yaw_rate = g_stationary ? 0.0f :
        vertical_yaw_rate(g_filter_x, g_filter_y, g_filter_z);

    now = Timebase_Micros();
    dt = (float)(uint32_t)(now - g_last_us) * 0.000001f;
    g_last_us = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.01f;
    if (!g_stationary) {
        g_yaw += yaw_rate * dt;
        update_attitude(g_filter_x, g_filter_y, g_filter_z, raw.ax, raw.ay, raw.az, dt);
    }

    data->accel_x_g = raw.ax;
    data->accel_y_g = raw.ay;
    data->accel_z_g = raw.az;
    data->gyro_x_dps = g_stationary ? 0.0f : g_filter_x;
    data->gyro_y_dps = g_stationary ? 0.0f : g_filter_y;
    data->gyro_z_dps = g_stationary ? 0.0f : g_filter_z;
    data->temperature_c = raw.temperature_c;
    data->yaw_deg = g_yaw;
    data->yaw_rate_dps = yaw_rate;
    data->sample_count++;
    return true;
}

/**
************************************************************************
* @brief      完成陀螺仪校准统计并写入零偏
* @param      void
* @retval     true 表示样本离散度和重力模长均符合要求
* @details    对十组均值取中值，随后重置滤波器、姿态和航向零点
************************************************************************
**/
static bool finish_calibration(void)
{
    float mean_x, mean_y, mean_z, var_x, var_y, var_z, accel_norm;
    uint8_t i;

    mean_x = g_calibration.sx / g_calibration.samples;
    mean_y = g_calibration.sy / g_calibration.samples;
    mean_z = g_calibration.sz / g_calibration.samples;
    var_x = g_calibration.sx2 / g_calibration.samples - mean_x * mean_x;
    var_y = g_calibration.sy2 / g_calibration.samples - mean_y * mean_y;
    var_z = g_calibration.sz2 / g_calibration.samples - mean_z * mean_z;
    if (var_x < 0.0f) var_x = 0.0f;
    if (var_y < 0.0f) var_y = 0.0f;
    if (var_z < 0.0f) var_z = 0.0f;
    if (sqrtf(var_x) > CAL_STD_LIMIT_DPS || sqrtf(var_y) > CAL_STD_LIMIT_DPS ||
        sqrtf(var_z) > CAL_STD_LIMIT_DPS) return false;

    for (i = 0U; i < CAL_BLOCKS; i++) {
        g_calibration.block_x[i] /= g_calibration.block_size;
        g_calibration.block_y[i] /= g_calibration.block_size;
        g_calibration.block_z[i] /= g_calibration.block_size;
    }
    g_bias_x = median10(g_calibration.block_x);
    g_bias_y = median10(g_calibration.block_y);
    g_bias_z = median10(g_calibration.block_z);
    g_cal_temperature_c = g_calibration.st / g_calibration.samples;
    accel_norm = sqrtf(g_calibration.sax * g_calibration.sax +
                       g_calibration.say * g_calibration.say +
                       g_calibration.saz * g_calibration.saz) /
                 g_calibration.samples;
    if (accel_norm < 0.94f || accel_norm > 1.06f) return false;

    reset_attitude(g_calibration.sax / g_calibration.samples,
                   g_calibration.say / g_calibration.samples,
                   g_calibration.saz / g_calibration.samples);
    g_filter_ready = false;
    g_stationary_count = 0U;
    g_stationary = false;
    g_previous_valid = false;
    g_last_us = Timebase_Micros();
    return true;
}

/**
************************************************************************
* @brief      启动一次非阻塞陀螺仪静止校准
* @param      samples：需要接收的有效样本数，最少 100
* @retval     true 表示校准任务已启动，false 表示参数或设备状态无效
* @details    清空上次统计并把零偏暂时清零，后续由 5 ms 周期服务采样
************************************************************************
**/
bool ICM42688_CalibrationStart(uint16_t samples)
{
    uint8_t i;

    if (!g_present || samples < 100U ||
        g_calibration.status == ICM42688_CAL_RUNNING) {
        return false;
    }
    g_calibration = (CalibrationContext){0};
    g_calibration.samples = samples;
    g_calibration.block_size = (uint16_t)(samples / CAL_BLOCKS);
    if (g_calibration.block_size == 0U) return false;
    for (i = 0U; i < CAL_BLOCKS; i++) {
        g_calibration.block_x[i] = 0.0f;
        g_calibration.block_y[i] = 0.0f;
        g_calibration.block_z[i] = 0.0f;
    }
    g_bias_x = g_bias_y = g_bias_z = 0.0f;
    g_previous_valid = false;
    g_calibration.status = ICM42688_CAL_RUNNING;
    return true;
}

/**
************************************************************************
* @brief      执行一次非阻塞陀螺仪校准采样
* @param      void
* @retval     void
* @details    每次最多读取一个样本；运动、噪声或连续缺帧超限时立即标记失败
************************************************************************
**/
void ICM42688_CalibrationService(void)
{
    RawImu r;
    float norm2;
    uint8_t block;

    if (g_calibration.status != ICM42688_CAL_RUNNING) return;
    g_calibration.attempts++;
    if (g_calibration.attempts >
        (uint32_t)g_calibration.samples * 3U) {
        g_calibration.status = ICM42688_CAL_FAILED;
        return;
    }
    if (!read_raw(&r)) return;

    norm2 = r.ax * r.ax + r.ay * r.ay + r.az * r.az;
    if (fabsf(r.gx) > CAL_GYRO_LIMIT_DPS ||
        fabsf(r.gy) > CAL_GYRO_LIMIT_DPS ||
        fabsf(r.gz) > CAL_GYRO_LIMIT_DPS ||
        norm2 < 0.8836f || norm2 > 1.1236f) {
        g_calibration.status = ICM42688_CAL_FAILED;
        return;
    }

    block = (uint8_t)(g_calibration.accepted /
                      g_calibration.block_size);
    if (block >= CAL_BLOCKS) block = CAL_BLOCKS - 1U;
    g_calibration.block_x[block] += r.gx;
    g_calibration.block_y[block] += r.gy;
    g_calibration.block_z[block] += r.gz;
    g_calibration.sx += r.gx;
    g_calibration.sy += r.gy;
    g_calibration.sz += r.gz;
    g_calibration.sx2 += r.gx * r.gx;
    g_calibration.sy2 += r.gy * r.gy;
    g_calibration.sz2 += r.gz * r.gz;
    g_calibration.sax += r.ax;
    g_calibration.say += r.ay;
    g_calibration.saz += r.az;
    g_calibration.st += r.temperature_c;
    g_calibration.accepted++;

    if (g_calibration.accepted == g_calibration.samples) {
        g_calibration.status = finish_calibration() ?
            ICM42688_CAL_SUCCESS : ICM42688_CAL_FAILED;
    }
}

/**
************************************************************************
* @brief      查询陀螺仪校准状态
* @param      void
* @retval     当前校准状态
* @details    供 IMU 健康服务判断采样是否完成，不会改变内部状态
************************************************************************
**/
Icm42688CalibrationStatus ICM42688_CalibrationGetStatus(void)
{
    return g_calibration.status;
}

bool ICM42688_IsPresent(void) { return g_present; }
bool ICM42688_IsStationary(void) { return g_stationary; }
uint8_t ICM42688_WhoAmI(void) { return g_who; }
uint32_t ICM42688_InvalidSamples(void) { return g_invalid_samples; }
