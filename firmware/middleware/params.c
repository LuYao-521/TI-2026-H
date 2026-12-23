#include "params.h"
#include "board_config.h"
#include "ti_msp_dl_config.h"

#define PARAM_ADDRESS (0x0001F000U)
#define PARAM_MAGIC   (0x50323632U) /* "P262": PID parameter layout v2 */
#define PARAM_LINE_PROFILE_VERSION       (2U)
#define PARAM_LEGACY_FAST_SPEED_MM_S     (450)
#define PARAM_DEFAULT_FAST_SPEED_MM_S    (350)

typedef struct {
    uint32_t magic;
    AppParams params;
    uint32_t checksum;
    /* 记录固定为 64 字节，确保每次 64 位 Flash 编程都不会越过栈对象。 */
} FlashRecord;

_Static_assert(sizeof(FlashRecord) == 64U, "FlashRecord must be 64 bytes");

/**
************************************************************************
* @brief      计算参数记录的 FNV-1a 校验值
* @param      data：待校验字节
* @param      length：字节长度
* @retval     32 位校验结果
* @details    用于检测片内 Flash 参数记录损坏或布局不匹配
************************************************************************
**/
static uint32_t checksum(const uint8_t *data, uint32_t length)
{
    uint32_t hash = 2166136261U;
    uint32_t i;
    for (i = 0U; i < length; i++) { hash ^= data[i]; hash *= 16777619U; }
    return hash;
}

/**
************************************************************************
* @brief      将旧 Flash 中的循迹硬件配置迁移到当前六路板卡
* @param      params：已经加载或刚恢复默认值的参数
* @retval     void
* @details    仅在传感器数量或极性不匹配时重置循迹参数，保留已调好的速度和航向 PID
************************************************************************
**/
static void normalize_line_params(AppParams *params)
{
    if ((params->line_count != BOARD_LINE_SENSOR_COUNT) ||
        (params->line_active_low != BOARD_LINE_ACTIVE_LOW)) {
        params->line_kp = 55.0f;
        params->line_kd = 0.20f;
        params->cruise_mm_s = PARAM_DEFAULT_FAST_SPEED_MM_S;
    }
    if (params->cruise_mm_s < 200 || params->cruise_mm_s > 600) {
        params->cruise_mm_s = PARAM_DEFAULT_FAST_SPEED_MM_S;
    }
    if (params->balance_mm_s < 100 || params->balance_mm_s > 500) {
        params->balance_mm_s = 250;
    }
    /*
     * 上一版 Flash 的快速模式默认速度为 450 mm/s。仅在首次迁移且数值仍为
     * 该默认值时恢复到已验证的 350 mm/s，保留现场已经调好的 PID 和其他参数。
     */
    if (params->reserved[0] < PARAM_LINE_PROFILE_VERSION) {
        if (params->cruise_mm_s == PARAM_LEGACY_FAST_SPEED_MM_S) {
            params->cruise_mm_s = PARAM_DEFAULT_FAST_SPEED_MM_S;
        }
        params->reserved[0] = PARAM_LINE_PROFILE_VERSION;
    }
    params->line_count = BOARD_LINE_SENSOR_COUNT;
    params->line_active_low = BOARD_LINE_ACTIVE_LOW;
}

void Params_Default(AppParams *params)
{
    *params = (AppParams){
        .speed_kp = 6.0f, .speed_ki = 3.5f, .speed_kd = 0.0f,
        .yaw_angle_kp = 1.5f, .yaw_angle_ki = 0.0f, .yaw_angle_kd = 0.0f,
        .yaw_rate_kp = 1.0f, .yaw_rate_ki = 0.02f, .yaw_rate_kd = 0.0f,
        .line_kp = 55.0f, .line_kd = 0.20f,
        .motor_limit = 650, .cruise_mm_s = PARAM_DEFAULT_FAST_SPEED_MM_S,
        .line_count = BOARD_LINE_SENSOR_COUNT,
        .line_active_low = BOARD_LINE_ACTIVE_LOW,
        .balance_mm_s = 250,
        .reserved = {PARAM_LINE_PROFILE_VERSION, 0U, 0U, 0U}
    };
}

bool Params_Load(AppParams *params)
{
    const FlashRecord *record = (const FlashRecord *)PARAM_ADDRESS;
    if ((record->magic != PARAM_MAGIC) ||
        (record->checksum != checksum((const uint8_t *)&record->params, sizeof(record->params)))) {
        Params_Default(params);
        return false;
    }
    *params = record->params;
    normalize_line_params(params);
    return true;
}

bool Params_Save(const AppParams *params)
{
    FlashRecord record = {0};
    uint32_t address;
    uint32_t offset;
    DL_FLASHCTL_COMMAND_STATUS status;
    record.magic = PARAM_MAGIC;
    record.params = *params;
    record.checksum = checksum((const uint8_t *)&record.params, sizeof(record.params));
    __disable_irq();
    DL_FlashCTL_unprotectSector(FLASHCTL, PARAM_ADDRESS, DL_FLASHCTL_REGION_SELECT_MAIN);
    status = DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, PARAM_ADDRESS,
                                            DL_FLASHCTL_COMMAND_SIZE_SECTOR);
    if (status != DL_FLASHCTL_COMMAND_STATUS_FAILED) {
        for (offset = 0U; offset < sizeof(record); offset += 8U) {
            address = PARAM_ADDRESS + offset;
            DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
            status = DL_FlashCTL_programMemoryFromRAM64WithECCGenerated(
                FLASHCTL, address, (uint32_t *)((uint8_t *)&record + offset));
            if (status == DL_FLASHCTL_COMMAND_STATUS_FAILED) break;
        }
    }
    __enable_irq();
    return (status != DL_FLASHCTL_COMMAND_STATUS_FAILED);
}
