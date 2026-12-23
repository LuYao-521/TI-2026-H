#include "menu_ui.h"
#include "oled.h"

#include <stdbool.h>
#include <stddef.h>

static const char *const g_mode_names[MODE_COUNT] = {
    "SELF TEST", "MOTOR ENC", "SPEED LOOP", "PID TUNE", "Q2 FAST LAP",
    "LINE BALANCE", "IMU STREAM", "ACCEL FF", "Q3 BALL +/-5", "Q4 A-B BALL",
    "Q5 LAP BALL", "Q6 ANY BALL", "X42 UART", "VISION UART", "WIRELESS",
    "X42 ANGLE", "PARAM SAVE"
};

static const AppMode g_competition_modes[] = {
    MODE_LINE_FAST,
    MODE_BALL_TEST,
    MODE_Q4_BALANCE,
    MODE_Q5_BALANCE,
    MODE_Q6_BALANCE
};

static bool g_debug_menu;

/**
************************************************************************
* @brief      Find an application mode inside a menu list
* @param      modes: selectable mode list
* @param      count: number of entries in modes
* @param      selected: mode to locate
* @retval     index of selected, or zero when it is not present
* @details    Keeps list membership and wrap handling private to the UI module.
************************************************************************
**/
static uint8_t mode_index(const AppMode *modes, uint8_t count,
                          AppMode selected)
{
    uint8_t index;

    for (index = 0U; index < count; index++) {
        if (modes[index] == selected) return index;
    }
    return 0U;
}

const char *MenuUI_ModeName(AppMode mode)
{
    if ((uint32_t)mode >= (uint32_t)MODE_COUNT) return "UNKNOWN";
    return g_mode_names[mode];
}

void MenuUI_DrawMain(AppMode selected)
{
    uint8_t row;
    uint8_t count = g_debug_menu ? (uint8_t)MODE_COUNT :
        (uint8_t)(sizeof(g_competition_modes) / sizeof(g_competition_modes[0]));
    uint8_t selected_index;
    uint8_t first;

    if (g_debug_menu) {
        selected_index = (uint8_t)selected;
    } else {
        selected_index = mode_index(g_competition_modes, count, selected);
    }
    first = (selected_index >= 5U) ? (uint8_t)(selected_index - 4U) : 0U;
    OLED_Clear();
    OLED_Puts(0U, 0U, g_debug_menu ? "DEBUG MENU" : "CAR26 RACE");
    for (row = 0U; row < 5U && first + row < count; row++) {
        AppMode mode = g_debug_menu ?
            (AppMode)(first + row) : g_competition_modes[first + row];
        OLED_Puts((uint8_t)(row + 1U), 0U,
            ((first + row) == selected_index) ? ">" : " ");
        OLED_Puts((uint8_t)(row + 1U), 8U, g_mode_names[mode]);
    }
    OLED_Puts(7U, 0U, g_debug_menu ? "HOLD BACK:RACE" : "HOLD BACK:DEBUG");
}

AppMode MenuUI_PreviousMode(AppMode selected)
{
    if (g_debug_menu) {
        return selected == 0 ? (MODE_COUNT - 1) :
            (AppMode)(selected - 1);
    }
    {
        const uint8_t count = (uint8_t)(sizeof(g_competition_modes) /
                                        sizeof(g_competition_modes[0]));
        uint8_t index = mode_index(g_competition_modes, count, selected);
        index = index == 0U ? (uint8_t)(count - 1U) : (uint8_t)(index - 1U);
        return g_competition_modes[index];
    }
}

AppMode MenuUI_NextMode(AppMode selected)
{
    if (g_debug_menu) {
        return (AppMode)(((uint8_t)selected + 1U) % (uint8_t)MODE_COUNT);
    }
    {
        const uint8_t count = (uint8_t)(sizeof(g_competition_modes) /
                                        sizeof(g_competition_modes[0]));
        uint8_t index = mode_index(g_competition_modes, count, selected);
        return g_competition_modes[(uint8_t)((index + 1U) % count)];
    }
}

void MenuUI_ToggleDebug(AppMode *selected)
{
    if (selected == NULL) return;
    g_debug_menu = !g_debug_menu;
    *selected = g_debug_menu ? MODE_SELF_TEST : MODE_LINE_FAST;
    MenuUI_DrawMain(*selected);
}

void MenuUI_DrawPidSelect(uint8_t selection)
{
    OLED_Clear();
    OLED_Puts(0U, 0U, "PID TUNE");
    OLED_Puts(2U, 0U, selection == 0U ? ">STRAIGHT" : " STRAIGHT");
    OLED_Puts(3U, 0U, selection == 1U ? ">YAW +90" : " YAW +90");
    OLED_Puts(5U, 0U, "UP DN SELECT");
    OLED_Puts(6U, 0U, "OK ENTER");
    OLED_Puts(7U, 0U, "BACK E-STOP");
}

void MenuUI_DrawPidTest(PidTuneScreen screen, int16_t speed_target,
                        float yaw_target)
{
    OLED_Clear();
    OLED_Puts(0U, 0U, screen == PID_TUNE_SPEED ? "PID STRAIGHT" : "PID YAW HOLD");
    if (screen == PID_TUNE_SPEED) {
        OLED_PrintInt(2U, 0U, "SET MM/S:", speed_target);
    } else {
        OLED_PrintInt(2U, 0U, "SET DEG:", (int32_t)yaw_target);
    }
    OLED_Puts(4U, 0U, "UP DN TARGET");
    OLED_Puts(5U, 0U, "OK START STOP");
    OLED_Puts(7U, 0U, "BACK E-STOP");
}
