//
// Created by 29075 on 2026/5/2.
//

#ifndef COD_H7_TEMPLATE_REFEREE_H
#define COD_H7_TEMPLATE_REFEREE_H

#include "Referee_System.h"
#include "robot_def.h"

typedef struct
{
    uint8_t ui_tx_enabled;
    uint8_t center_circle_added;
    uint8_t last_graph_op;
    uint8_t ui_seq;
    uint8_t robot_color;
    uint8_t robot_id;
    uint16_t client_id;
    uint8_t receiver_robot_id;
    uint32_t ui_send_count;
    uint32_t last_send_tick_ms;
    uint16_t circle_x;
    uint16_t circle_y;
    uint16_t circle_radius;
    uint8_t circle_color;
    uint8_t circle_layer;
    uint16_t last_tx_cmd_id;
    uint16_t last_tx_sub_cmd_id;
    uint16_t last_tx_len;
    uint8_t last_tx_raw[32];
} Referee_UI_Debug_t;

extern uint8_t g_referee_ui_tx_enabled;
extern Referee_UI_Debug_t g_referee_ui_debug;

/**
 * @brief 初始化裁判系统交互任务(UI和多机通信)
 *
 */
void UITaskInit(Referee_Interactive_info_t *UI_data);

/**
 * @brief 在referee task之前调用，用于绘制静态UI
 */
void MyUIInit(void);

/**
 * @brief 裁判系统交互任务(UI刷新和多机通信)，需在 FreeRTOS 任务的 while(1) 中调用
 */
void UITask(void);

/**
 * @brief 请求在 Referee_Task 中执行一次 UI 强制重建
 */
void Referee_UI_RequestRefresh(void);



#endif //COD_H7_TEMPLATE_REFEREE_H在·
