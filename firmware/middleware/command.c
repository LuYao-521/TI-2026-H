#include "command.h"
#include "uart_link.h"

static char g_line[64];
static uint8_t g_length;
static uint8_t g_idle_ms;

/**
************************************************************************
* @brief      忽略大小写匹配命令关键字
* @param      a：收到的命令字符串
* @param      b：期望关键字
* @retval     true 表示关键字完整匹配
* @details    允许收到的关键字后紧跟字符串结束或一个空格参数分隔符
************************************************************************
**/
static bool match(const char *a, const char *b)
{
    while (*a && *b) {
        char ca = *a++, cb = *b++;
        if (ca >= 'a' && ca <= 'z') ca = (char)(ca - 32);
        if (cb >= 'a' && cb <= 'z') cb = (char)(cb - 32);
        if (ca != cb) return false;
    }
    return (*b == '\0' && (*a == '\0' || *a == ' '));
}

/**
************************************************************************
* @brief      从文本当前位置解析一个简单浮点数
* @param      text：输入输出字符串指针，返回时指向数字之后
* @retval     解析得到的有符号浮点值
* @details    支持正负号和小数，不支持指数格式
************************************************************************
**/
static float number(const char **text)
{
    float value = 0.0f;
    float scale = 0.1f;
    bool fraction = false;
    float sign = 1.0f;
    while (**text == ' ') (*text)++;
    if (**text == '-') { sign = -1.0f; (*text)++; }
    else if (**text == '+') { (*text)++; }
    while ((**text >= '0' && **text <= '9') || **text == '.') {
        if (**text == '.') { fraction = true; (*text)++; continue; }
        if (fraction) { value += (float)(**text - '0') * scale; scale *= 0.1f; }
        else value = value * 10.0f + (float)(**text - '0');
        (*text)++;
    }
    return value * sign;
}

/**
************************************************************************
* @brief      将完整命令行解析为 Command 对象
* @param      command：用于接收命令类型和参数的指针
* @retval     true 表示命令关键字有效，false 表示未知命令
* @details    从模块行缓冲 g_line 读取，不执行具体业务动作
************************************************************************
**/
static bool parse(Command *command)
{
    const char *p = g_line;
    command->type = COMMAND_NONE; command->a = 0.0f; command->b = 0.0f; command->c = 0.0f;
    if (match(p, "STOP")) command->type = COMMAND_STOP;
    else if (match(p, "SAVE")) command->type = COMMAND_SAVE;
    else if (match(p, "DEFAULT")) command->type = COMMAND_DEFAULTS;
    else if (match(p, "HELP")) command->type = COMMAND_HELP;
    else if (match(p, "START")) command->type = COMMAND_START;
    else if (match(p, "GYRO CAL")) command->type = COMMAND_GYRO_CAL;
    else if (match(p, "RUN SPEED")) command->type = COMMAND_RUN_SPEED;
    else if (match(p, "RUN YAW")) command->type = COMMAND_RUN_YAW;
    else if (match(p, "LINE START")) command->type = COMMAND_LINE_START;
    else if (match(p, "LINE BAL SPEED")) {
        p += 14; command->type = COMMAND_LINE_BALANCE_SPEED;
        command->a = number(&p);
    }
    else if (match(p, "LINE FAST")) command->type = COMMAND_LINE_FAST;
    else if (match(p, "LINE BAL")) command->type = COMMAND_LINE_BALANCE;
    else if (match(p, "LINE STOP")) command->type = COMMAND_LINE_STOP;
    else if (match(p, "LINE GET")) command->type = COMMAND_LINE_GET;
    else if (match(p, "LINE PID")) {
        p += 8; command->type = COMMAND_LINE_PID;
        command->a = number(&p); command->b = number(&p);
    }
    else if (match(p, "LINE SPEED")) {
        p += 10; command->type = COMMAND_LINE_SPEED;
        command->a = number(&p);
    }
    else if (match(p, "PID SPEED")) {
        p += 9; command->type = COMMAND_PID_SPEED;
        command->a = number(&p); command->b = number(&p); command->c = number(&p);
    }
    else if (match(p, "PID ANGLE")) {
        p += 9; command->type = COMMAND_PID_ANGLE;
        command->a = number(&p); command->b = number(&p); command->c = number(&p);
    }
    else if (match(p, "PID RATE")) {
        p += 8; command->type = COMMAND_PID_RATE;
        command->a = number(&p); command->b = number(&p); command->c = number(&p);
    }
    else if (match(p, "TARGET SPEED")) {
        p += 12; command->type = COMMAND_TARGET_SPEED; command->a = number(&p);
    }
    else if (match(p, "TARGET YAW")) {
        p += 10; command->type = COMMAND_TARGET_YAW; command->a = number(&p);
    }
    else if (match(p, "MODE")) { p += 4; command->type = COMMAND_MODE; command->a = number(&p); }
    else if (match(p, "MOTOR")) { p += 5; command->type = COMMAND_MOTOR; command->a = number(&p); command->b = number(&p); }
    return command->type != COMMAND_NONE;
}

void Command_Init(void)
{
    g_length = 0U;
    g_idle_ms = 0U;
    UartLink_Puts(UART_LINK_RADIO, "CAR26 READY\r\nTYPE HELP\r\n");
}

bool Command_Poll(Command *command)
{
    uint8_t byte;
    bool received = false;
    while (UartLink_Read(UART_LINK_RADIO, &byte)) {
        received = true;
        g_idle_ms = 0U;
        if (byte == '\r' || byte == '\n') {
            if (g_length == 0U) continue;
            g_line[g_length] = '\0'; g_length = 0U;
            return parse(command);
        }
        if (g_length < sizeof(g_line) - 1U) g_line[g_length++] = (char)byte;
        else g_length = 0U;
    }
    if (!received && g_length != 0U) {
        if (g_idle_ms < 20U) g_idle_ms++;
        if (g_idle_ms >= 20U) {
            g_line[g_length] = '\0';
            g_length = 0U;
            g_idle_ms = 0U;
            return parse(command);
        }
    }
    return false;
}
