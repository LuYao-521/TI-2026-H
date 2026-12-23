#ifndef MENU_UI_H
#define MENU_UI_H

#include "app_modes.h"

#include <stdint.h>

/**
************************************************************************
* @brief      绘制 OLED 主菜单
* @param      selected：当前选中的菜单模式
* @retval     void
* @details    根据选中项自动调整可见窗口并显示选择箭头
************************************************************************
**/
void MenuUI_DrawMain(AppMode selected);

/**
************************************************************************
* @brief      获取菜单模式的显示名称
* @param      mode：菜单模式
* @retval     指向只读模式名称字符串的指针
* @details    mode 必须位于 0 到 MODE_COUNT-1 范围内
************************************************************************
**/
const char *MenuUI_ModeName(AppMode mode);

/**
************************************************************************
* @brief      Select the previous item in the active OLED menu
* @param      selected: currently selected application mode
* @retval     previous selectable application mode
* @details    The competition menu exposes Q2-Q5 only; the hidden debug menu
*             traverses every application mode.
************************************************************************
**/
AppMode MenuUI_PreviousMode(AppMode selected);

/**
************************************************************************
* @brief      Select the next item in the active OLED menu
* @param      selected: currently selected application mode
* @retval     next selectable application mode
* @details    Selection wraps inside the active competition or debug menu.
************************************************************************
**/
AppMode MenuUI_NextMode(AppMode selected);

/**
************************************************************************
* @brief      Toggle between the competition menu and hidden debug menu
* @param      selected: selection updated to the first item of the new menu
* @retval     void
* @details    Called only from the stopped main menu after a long BACK press.
************************************************************************
**/
void MenuUI_ToggleDebug(AppMode *selected);

/**
************************************************************************
* @brief      绘制 PID 调试类型选择页
* @param      selection：0 为直线速度，1 为定角转向
* @retval     void
* @details    仅绘制界面，不启动电机或闭环控制
************************************************************************
**/
void MenuUI_DrawPidSelect(uint8_t selection);

/**
************************************************************************
* @brief      绘制 PID 调试运行页
* @param      screen：当前 PID 调试页面
* @param      speed_target：直线速度目标，单位 mm/s
* @param      yaw_target：转向角目标，单位 deg
* @retval     void
* @details    根据调试类型显示对应目标值和按键说明
************************************************************************
**/
void MenuUI_DrawPidTest(PidTuneScreen screen, int16_t speed_target,
                        float yaw_target);

#endif
