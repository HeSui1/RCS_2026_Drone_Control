#include "judgement_ui_compat.h"
#include "referee_protocol.h"
#include "referee_UI.h"
#include "CRC.h"
#include "bsp_uart.h"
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
    Graph_Data_t g[5];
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
    JUDG_LineDraw(&g[3], "L1 ", op, 1, UI_Color_Main, 2, (uint32_t)(cx - 100U), (uint32_t)(cy + 30U), (uint32_t)(cx - 100U), (uint32_t)(cy - 30U));
    JUDG_LineDraw(&g[4], "R1 ", op, 1, UI_Color_Main, 2, (uint32_t)(cx + 100U), (uint32_t)(cy + 30U), (uint32_t)(cx + 100U), (uint32_t)(cy - 30U));

    JUDG_UIRefresh(id, 5U, g);
    s_graph_inited = 1U;
}
