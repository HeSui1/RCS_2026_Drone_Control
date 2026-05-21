#include "judgement_ui_compat.h"
#include "referee_protocol.h"
#include "referee_UI.h"
#include "CRC.h"
#include "bsp_uart.h"
#include "Control_Task.h"
#include "VT03.h"
#include <string.h>

#pragma pack(1)
typedef struct
{
    uint8_t sof;
    uint16_t data_length;
    uint8_t seq;
    uint8_t crc8;
} frame_header_t;

typedef struct
{
    frame_header_t txFrameHeader;
			uint16_t CMD;
    robot_interaction_data_t txID;
    uint16_t FrameTail;
} communatian_data_graphic_t;
#pragma pack()

static uint8_t s_ui_seq = 0U;
static uint8_t s_uart_tx[200];
static uint8_t s_graph_inited = 0U;

#define UI_AIM_CENTER_X 960U
#define UI_AIM_CENTER_Y 540U
#define UI_PITCH_TEXT_X (UI_AIM_CENTER_X + 530U)
#define UI_PITCH_TEXT_Y (UI_AIM_CENTER_Y + 100U)
#define UI_VT03_TEXT_X UI_PITCH_TEXT_X
#define UI_VT03_TEXT_Y (UI_PITCH_TEXT_Y - 40U)
#define UI_GIMBAL_TEXT_X UI_PITCH_TEXT_X
#define UI_GIMBAL_TEXT_Y (UI_VT03_TEXT_Y - 40U)
#define UI_FIREMODE_TEXT_X UI_PITCH_TEXT_X
#define UI_FIREMODE_TEXT_Y (UI_GIMBAL_TEXT_Y - 40U)
#define UI_FRICTION_CUR_TEXT_X UI_PITCH_TEXT_X
#define UI_FRICTION_CUR_TEXT_Y (UI_FIREMODE_TEXT_Y - 40U)
#define UI_LOADER_CUR_TEXT_X UI_PITCH_TEXT_X
#define UI_LOADER_CUR_TEXT_Y (UI_FRICTION_CUR_TEXT_Y - 40U)
#define UI_RECOVER_TEXT_X UI_PITCH_TEXT_X
#define UI_RECOVER_TEXT_Y (UI_LOADER_CUR_TEXT_Y - 40U)
#define UI_PITCH_TEXT_SIZE 36U
#define UI_STATUS_TEXT_SIZE 32U

static void JUDG_LineDraw(Graph_Data_t *image, const char name[3], uint32_t op, uint32_t layer, uint32_t color, uint32_t width,
                          uint32_t sx, uint32_t sy, uint32_t ex, uint32_t ey)
{
    memset(image, 0, sizeof(Graph_Data_t));
    image->graphic_name[0] = (uint8_t)name[0];
    image->graphic_name[1] = (uint8_t)name[1];
    image->graphic_name[2] = (uint8_t)name[2];
    image->operate_tpye = op;
    image->graphic_tpye = UI_Graph_Line;
    image->layer = layer;
    image->color = color;
    image->width = width;
    image->start_x = sx;
    image->start_y = sy;
    image->end_x = ex;
    image->end_y = ey;
}

static void JUDG_CircleDraw(Graph_Data_t *image, const char name[3], uint32_t op, uint32_t layer, uint32_t color, uint32_t width,
                            uint32_t cx, uint32_t cy, uint32_t radius)
{
    memset(image, 0, sizeof(Graph_Data_t));
    image->graphic_name[0] = (uint8_t)name[0];
    image->graphic_name[1] = (uint8_t)name[1];
    image->graphic_name[2] = (uint8_t)name[2];
    image->operate_tpye = op;
    image->graphic_tpye = UI_Graph_Circle;
    image->layer = layer;
    image->color = color;
    image->width = width;
    image->start_x = cx;
    image->start_y = cy;
    image->radius = radius;
}

static void JUDG_UIRefresh(referee_id_t *id, uint8_t cnt, Graph_Data_t *images)
{
    uint8_t data_len;
    uint16_t frame_len;
    communatian_data_graphic_t graphic_head;
    uint16_t sub_id;

    if ((id == NULL) || (images == NULL))
    {
        return;
    }
    if (!((cnt == 1U) || (cnt == 2U) || (cnt == 5U) || (cnt == 7U)))
    {
        return;
    }

    if (cnt == 1U)
    {
        sub_id = UI_Data_ID_Draw1;
    }
    else if (cnt == 2U)
    {
        sub_id = UI_Data_ID_Draw2;
    }
    else if (cnt == 5U)
    {
        sub_id = UI_Data_ID_Draw5;
    }
    else
    {
        sub_id = UI_Data_ID_Draw7;
    }

    memset(s_uart_tx, 0, sizeof(s_uart_tx));
    graphic_head.txFrameHeader.sof = REFEREE_SOF;
    graphic_head.txFrameHeader.data_length = (uint16_t)(Interactive_Data_LEN_Head + cnt * UI_Operate_LEN_PerDraw);
    graphic_head.txFrameHeader.seq = s_ui_seq;

    memcpy(s_uart_tx, &graphic_head.txFrameHeader, sizeof(frame_header_t));
    Append_CRC8_Check_Sum(s_uart_tx, sizeof(frame_header_t));

    graphic_head.CMD = ID_student_interactive;
    graphic_head.txID.data_cmd_id = sub_id;
    graphic_head.txID.sender_id = id->Robot_ID;
    graphic_head.txID.receiver_id = id->Cilent_ID;

    memcpy(s_uart_tx + 5, (uint8_t *)&graphic_head.CMD, 8);
    memcpy(s_uart_tx + 13, images, (uint16_t)(cnt * sizeof(Graph_Data_t)));

    data_len = (uint8_t)(Interactive_Data_LEN_Head + cnt * UI_Operate_LEN_PerDraw);
    frame_len = (uint16_t)(LEN_HEADER + LEN_CMDID + data_len + LEN_TAIL);
    Append_CRC16_Check_Sum(s_uart_tx, frame_len);
    RefereeSend(s_uart_tx, frame_len);
    s_ui_seq++;
}

void JudgementUICompat_Init(void)
{
    s_graph_inited = 0U;
}

void JudgementUICompat_DeleteAll(referee_id_t *id)
{
    if (id == NULL)
    {
        return;
    }
    UIDelete(id, UI_Data_Del_ALL, 0U);
    s_graph_inited = 0U;
}

void JudgementUICompat_DrawAim5(referee_id_t *id, uint8_t force_add)
{
    Graph_Data_t g[7];
    uint32_t op = UI_Graph_Change;
    uint16_t cx = UI_AIM_CENTER_X;
    uint16_t cy = UI_AIM_CENTER_Y;

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    JUDG_CircleDraw(&g[0], "aim", op, 2, UI_Color_Main, 2, cx, cy, 20);
    JUDG_LineDraw(&g[1], "aml", op, 2, UI_Color_Main, 2, cx, (uint32_t)(cy + 20U), cx, (uint32_t)(cy - 20U));
    JUDG_LineDraw(&g[2], "amh", op, 2, UI_Color_Main, 2, (uint32_t)(cx - 20U), cy, (uint32_t)(cx + 20U), cy);

    /* Upper ladder helps compensate when impacts sit above the optical center. */
    JUDG_LineDraw(&g[3], "a01", op, 1, UI_Color_Main, 2, cx, (uint32_t)(cy + 28U), cx, (uint32_t)(cy + 110U));
    JUDG_LineDraw(&g[4], "a02", op, 1, UI_Color_Main, 2, (uint32_t)(cx - 18U), (uint32_t)(cy + 42U), (uint32_t)(cx + 18U), (uint32_t)(cy + 42U));
    JUDG_LineDraw(&g[5], "a03", op, 1, UI_Color_Main, 2, (uint32_t)(cx - 26U), (uint32_t)(cy + 70U), (uint32_t)(cx + 26U), (uint32_t)(cy + 70U));
    JUDG_LineDraw(&g[6], "a04", op, 1, UI_Color_Main, 2, (uint32_t)(cx - 36U), (uint32_t)(cy + 98U), (uint32_t)(cx + 36U), (uint32_t)(cy + 98U));

    JUDG_UIRefresh(id, 7U, g);
    s_graph_inited = 1U;
}

void JudgementUICompat_DrawPitchText(referee_id_t *id, float pitch_deg, uint8_t force_add)
{
    String_Data_t pitch_text;
    uint32_t op = UI_Graph_Change;

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    /* Referee palette has no pure blue, cyan is the closest fixed blue-like color. */
    UICharDraw(&pitch_text, "pit", op, 3U, UI_Color_Cyan, UI_PITCH_TEXT_SIZE, 2U,
               UI_PITCH_TEXT_X, UI_PITCH_TEXT_Y, "P%.1f", (double)pitch_deg);
    UICharRefresh(id, pitch_text);
}

void JudgementUICompat_DrawVT03Status(referee_id_t *id, uint8_t force_add)
{
    static const char heartbeat_chars[4] = {'|', '/', '-', '\\'};
    String_Data_t vt03_text;
    uint32_t op = UI_Graph_Change;
    uint32_t color = UI_Color_Green;
    char heartbeat = heartbeat_chars[(HAL_GetTick() / 200U) & 0x03U];

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    if (vt03_info.is_lost)
    {
        color = UI_Color_Purplish_red;
        heartbeat = 'X';
    }

    UICharDraw(&vt03_text, "v03", op, 3U, color, UI_STATUS_TEXT_SIZE, 2U,
               UI_VT03_TEXT_X, UI_VT03_TEXT_Y, "VT:%s %c",
               vt03_info.is_lost ? "OFF" : "ON", heartbeat);
    UICharRefresh(id, vt03_text);
}

void JudgementUICompat_DrawFireMode(referee_id_t *id, uint8_t force_add)
{
    String_Data_t fire_mode_text;
    uint32_t op = UI_Graph_Change;
    const char *mode_str = "STOP";
    uint32_t color = UI_Color_White;

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    if (g_ui_loader_mode_state == LOAD_REVERSE)
    {
        color = UI_Color_Purplish_red;
        mode_str = "REV";
    }
    else if (g_ui_fire_mode_selected == LOAD_1_BULLET)
    {
        color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_Green : UI_Color_White;
        mode_str = "SINGLE";
    }
    else if (g_ui_fire_mode_selected == LOAD_3_BULLET)
    {
        color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_Green : UI_Color_White;
        mode_str = "TRIPLE";
    }
    else if (g_ui_fire_mode_selected == LOAD_BURSTFIRE)
    {
        color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_Green : UI_Color_White;
        mode_str = "BURST";
    }
    else
    {
        color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_White : UI_Color_Purplish_red;
        mode_str = "STOP";
    }

    UICharDraw(&fire_mode_text, "fmd", op, 3U, color, UI_STATUS_TEXT_SIZE, 2U,
               UI_FIREMODE_TEXT_X, UI_FIREMODE_TEXT_Y, "FM:%s", mode_str);
    UICharRefresh(id, fire_mode_text);
}

void JudgementUICompat_DrawGimbalEnable(referee_id_t *id, uint8_t force_add)
{
    String_Data_t gimbal_text;
    uint32_t op = UI_Graph_Change;
    uint32_t color = g_ui_gimbal_enabled_state ? UI_Color_Green : UI_Color_Purplish_red;

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    UICharDraw(&gimbal_text, "gmb", op, 3U, color, UI_STATUS_TEXT_SIZE, 2U,
               UI_GIMBAL_TEXT_X, UI_GIMBAL_TEXT_Y, "GM:%s",
               g_ui_gimbal_enabled_state ? "ON" : "OFF");
    UICharRefresh(id, gimbal_text);
}

void JudgementUICompat_DrawFrictionCurrent(referee_id_t *id, uint8_t force_add)
{
    String_Data_t friction_current_text;
    uint32_t op = UI_Graph_Change;

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    UICharDraw(&friction_current_text, "fct", op, 3U, UI_Color_White, UI_STATUS_TEXT_SIZE, 2U,
               UI_FRICTION_CUR_TEXT_X, UI_FRICTION_CUR_TEXT_Y, "FC:%d", (int)g_ui_friction_current);
    UICharRefresh(id, friction_current_text);
}

void JudgementUICompat_DrawLoaderCurrent(referee_id_t *id, uint8_t force_add)
{
    String_Data_t loader_current_text;
    uint32_t op = UI_Graph_Change;

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    UICharDraw(&loader_current_text, "lct", op, 3U, UI_Color_White, UI_STATUS_TEXT_SIZE, 2U,
               UI_LOADER_CUR_TEXT_X, UI_LOADER_CUR_TEXT_Y, "LC:%d", (int)g_ui_loader_current);
    UICharRefresh(id, loader_current_text);
}

void JudgementUICompat_DrawRecoverStatus(referee_id_t *id, uint8_t force_add)
{
    const BSP_UART_Comm_State_t *comm_state;
    String_Data_t recover_text;
    uint32_t op = UI_Graph_Change;
    uint32_t color = UI_Color_White;
    uint8_t recent_recover = 0U;
    uint32_t now_ms = HAL_GetTick();

    if (id == NULL)
    {
        return;
    }

    if ((s_graph_inited == 0U) || (force_add != 0U))
    {
        op = UI_Graph_ADD;
    }

    comm_state = BSP_UART_GetCommState();
    if (comm_state == NULL)
    {
        return;
    }

    if (((comm_state->referee_recover_count > 0U) &&
         ((now_ms - comm_state->referee_last_recover_tick_ms) < 3000U)) ||
        ((comm_state->vt03_recover_count > 0U) &&
         ((now_ms - comm_state->vt03_last_recover_tick_ms) < 3000U)))
    {
        recent_recover = 1U;
    }

    if (recent_recover != 0U)
    {
        color = UI_Color_Yellow;
    }
    else if ((comm_state->referee_recover_count > 0U) || (comm_state->vt03_recover_count > 0U))
    {
        color = UI_Color_Orange;
    }

    UICharDraw(&recover_text, "rcv", op, 3U, color, UI_STATUS_TEXT_SIZE, 2U,
               UI_RECOVER_TEXT_X, UI_RECOVER_TEXT_Y, "RC:R%lu V%lu%s",
               (unsigned long)comm_state->referee_recover_count,
               (unsigned long)comm_state->vt03_recover_count,
               (recent_recover != 0U) ? " *" : "");
    UICharRefresh(id, recover_text);
}
