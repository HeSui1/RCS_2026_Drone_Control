
	#include "referee_UI.h"

	/**
	 * @file referee_UI.C
	 * @author kidneygood (you@domain.com)
	 * @brief
	 * @version 0.1
	 * @date 2023-1-18
	 *
	 * @copyright Copyright (c) 2022
	 *
	 */
	#include "referee_UI.h"
	#include "string.h"
	#include "CRC.h"
	#include "stdio.h"
	#include "Referee_System.h"
	#include "Referee_Task.h"
	#include "bsp_uart.h"

static void UI_PackBitsLE(uint8_t *dst, uint32_t bit_offset, uint32_t bit_len, uint32_t value)
{
    uint32_t i;
    for (i = 0U; i < bit_len; i++)
    {
        if ((value & (1UL << i)) != 0U)
        {
            uint32_t pos = bit_offset + i;
            dst[pos >> 3] |= (uint8_t)(1U << (pos & 0x07U));
        }
    }
}

static void UI_PackGraphData15(const Graph_Data_t *graph, uint8_t out15[15])
{
    uint32_t bit = 0U;
    memset(out15, 0, 15U);

    out15[0] = graph->graphic_name[0];
    out15[1] = graph->graphic_name[1];
    out15[2] = graph->graphic_name[2];

    UI_PackBitsLE(&out15[3], bit, 3U, graph->operate_tpye); bit += 3U;
    UI_PackBitsLE(&out15[3], bit, 3U, graph->graphic_tpye); bit += 3U;
    UI_PackBitsLE(&out15[3], bit, 4U, graph->layer); bit += 4U;
    UI_PackBitsLE(&out15[3], bit, 4U, graph->color); bit += 4U;
    UI_PackBitsLE(&out15[3], bit, 9U, graph->start_angle); bit += 9U;
    UI_PackBitsLE(&out15[3], bit, 9U, graph->end_angle); bit += 9U;
    UI_PackBitsLE(&out15[3], bit, 10U, graph->width); bit += 10U;
    UI_PackBitsLE(&out15[3], bit, 11U, graph->start_x); bit += 11U;
    UI_PackBitsLE(&out15[3], bit, 11U, graph->start_y); bit += 11U;
    UI_PackBitsLE(&out15[3], bit, 10U, graph->radius); bit += 10U;
    UI_PackBitsLE(&out15[3], bit, 11U, graph->end_x); bit += 11U;
    UI_PackBitsLE(&out15[3], bit, 11U, graph->end_y);
}

void UIGraphRefreshBatch(referee_id_t *_id, Graph_Data_t *graphs, uint8_t cnt)
{
    uint16_t data_len;
    uint16_t frame_len;
    uint16_t i;
    uint16_t sub_cmd_id;
    static uint8_t buffer[200];

    if ((_id == NULL) || (graphs == NULL))
    {
        return;
    }
    if (!((cnt == 1U) || (cnt == 2U) || (cnt == 5U) || (cnt == 7U)))
    {
        return;
    }

    if (cnt == 1U)
    {
        sub_cmd_id = UI_Data_ID_Draw1;
    }
    else if (cnt == 2U)
    {
        sub_cmd_id = UI_Data_ID_Draw2;
    }
    else if (cnt == 5U)
    {
        sub_cmd_id = UI_Data_ID_Draw5;
    }
    else
    {
        sub_cmd_id = UI_Data_ID_Draw7;
    }

    data_len = (uint16_t)(Interactive_Data_LEN_Head + (uint16_t)cnt * UI_Operate_LEN_PerDraw);
    frame_len = (uint16_t)(LEN_HEADER + LEN_CMDID + data_len + LEN_TAIL);
    memset(buffer, 0, sizeof(buffer));

    buffer[0] = REFEREE_SOF;
    buffer[1] = (uint8_t)(data_len & 0xFFU);
    buffer[2] = (uint8_t)((data_len >> 8) & 0xFFU);
    buffer[3] = UI_Seq;
    buffer[4] = Get_CRC8_Check_Sum(buffer, LEN_CRC8, 0xFF);

    buffer[5] = (uint8_t)(ID_student_interactive & 0xFFU);
    buffer[6] = (uint8_t)((ID_student_interactive >> 8) & 0xFFU);
    buffer[7] = (uint8_t)(sub_cmd_id & 0xFFU);
    buffer[8] = (uint8_t)((sub_cmd_id >> 8) & 0xFFU);
    buffer[9] = (uint8_t)(_id->Robot_ID & 0xFFU);
    buffer[10] = (uint8_t)((_id->Robot_ID >> 8) & 0xFFU);
    buffer[11] = (uint8_t)(_id->Cilent_ID & 0xFFU);
    buffer[12] = (uint8_t)((_id->Cilent_ID >> 8) & 0xFFU);

    for (i = 0U; i < cnt; i++)
    {
        UI_PackGraphData15(&graphs[i], &buffer[13U + (uint16_t)i * UI_Operate_LEN_PerDraw]);
    }

    Append_CRC16_Check_Sum(buffer, frame_len);
    RefereeSend(buffer, frame_len);
    UI_Seq++;
}
	// 包序号
	/********************************************删除操作*************************************
	**参数：_id 对应的id结构体
			Del_Operate  对应头文件删除操作
			Del_Layer    要删除的层 取值0-9
	*****************************************************************************************/
	void UIDelete(referee_id_t *_id, uint8_t Del_Operate, uint8_t Del_Layer)
	{
		static UI_delete_t UI_delete_data;
		uint8_t temp_datalength = Interactive_Data_LEN_Head + UI_Operate_LEN_Del; // 计算交互数据长度

		UI_delete_data.FrameHeader.SOF = REFEREE_SOF;
		UI_delete_data.FrameHeader.DataLength = temp_datalength;
		UI_delete_data.FrameHeader.Seq = UI_Seq;
		UI_delete_data.FrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&UI_delete_data, LEN_CRC8, 0xFF);

		UI_delete_data.CmdID = ID_student_interactive;

		UI_delete_data.datahead.data_cmd_id = UI_Data_ID_Del;
		UI_delete_data.datahead.receiver_ID = _id->Cilent_ID;
		UI_delete_data.datahead.sender_ID = _id->Robot_ID;

		UI_delete_data.Delete_Operate = Del_Operate; // 删除操作
		UI_delete_data.Layer = Del_Layer;

		UI_delete_data.frametail = Get_CRC16_Check_Sum((uint8_t *)&UI_delete_data, LEN_HEADER + LEN_CMDID + temp_datalength, 0xFFFF);
		/* 填入0xFFFF,关于crc校验 */

		RefereeSend((uint8_t *)&UI_delete_data, LEN_HEADER + LEN_CMDID + temp_datalength + LEN_TAIL); // 发送

		UI_Seq++; // 包序号+1
	}
	/************************************************绘制直线*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Width    图形线宽
			Start_x、Start_y  起点xy坐标
			End_x、End_y   终点xy坐标
	**********************************************************************************************************/

	void UILineDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
					uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y)
	{
		int i;
		for (i = 0; i < 3 && graphname[i] != '\0'; i++) // 填充至‘0’为止
		{
			graph->graphic_name[2 - i] = graphname[i]; // 按内存地址增大方向填充，所以会有i与2-i
		}

		graph->operate_tpye = Graph_Operate;
		graph->graphic_tpye = UI_Graph_Line;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;

		graph->start_angle = 0;
		graph->end_angle = 0;
		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->radius = 0;
		graph->end_x = End_x;
		graph->end_y = End_y;
	}

	/************************************************绘制矩形*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Width    图形线宽
			Start_x、Start_y    起点xy坐标
			End_x、End_y        对角顶点xy坐标
	**********************************************************************************************************/
	void UIRectangleDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
						 uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x, uint32_t End_y)
	{
		int i;
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->graphic_name[2 - i] = graphname[i];
		}

		graph->graphic_tpye = UI_Graph_Rectangle;
		graph->operate_tpye = Graph_Operate;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;

		graph->start_angle = 0;
		graph->end_angle = 0;
		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->radius = 0;
		graph->end_x = End_x;
		graph->end_y = End_y;
	}

	/************************************************绘制整圆*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Width    图形线宽
			Start_x、Start_y    圆心xy坐标
			Graph_Radius  圆形半径
	**********************************************************************************************************/

	void UICircleDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
						uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t Graph_Radius)
	{
		int i;
		memset(graph, 0, sizeof(Graph_Data_t));
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->graphic_name[2 - i] = graphname[i];
		}

		graph->graphic_tpye = UI_Graph_Circle;
		graph->operate_tpye = Graph_Operate;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;

		graph->start_angle = 0;
		graph->end_angle = 0;
		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->radius = Graph_Radius;
		graph->end_x = 0;
		graph->end_y = 0;
	}
	/************************************************绘制椭圆*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Width    图形线宽
			Start_x、Start_y    圆心xy坐标
			End_x、End_y        xy半轴长度
	**********************************************************************************************************/
	void UIOvalDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
					uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t end_x, uint32_t end_y)
	{
		int i;
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->graphic_name[2 - i] = graphname[i];
		}

		graph->graphic_tpye = UI_Graph_Ellipse;
		graph->operate_tpye = Graph_Operate;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;
		graph->width = Graph_Width;

		graph->start_angle = 0;
		graph->end_angle = 0;
		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->radius = 0;
		graph->end_x = end_x;
		graph->end_y = end_y;
	}

	/************************************************绘制圆弧*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_StartAngle,Graph_EndAngle    起始终止角度
			Graph_Width    图形线宽
			Start_y,Start_y    圆心xy坐标
			x_Length,y_Length   xy半轴长度
	**********************************************************************************************************/

	void UIArcDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
					 uint32_t Graph_StartAngle, uint32_t Graph_EndAngle, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y,
					 uint32_t end_x, uint32_t end_y)
	{
		int i;
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->graphic_name[2 - i] = graphname[i];
		}

		graph->graphic_tpye = UI_Graph_Arc;
		graph->operate_tpye = Graph_Operate;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;

		graph->start_angle = Graph_StartAngle;
		graph->end_angle = Graph_EndAngle;
		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->radius = 0;
		graph->end_x = end_x;
		graph->end_y = end_y;
	}

	/************************************************绘制浮点型数据*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Size     字号
			Graph_Digit    小数位数
			Graph_Width    图形线宽
			Start_x、Start_y    开始坐标
			radius=a&0x3FF;   a为浮点数乘以1000后的32位整型数
			end_x=(a>>10)&0x7FF;
			end_y=(a>>21)&0x7FF;
	**********************************************************************************************************/

	void UIFloatDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
					 uint32_t Graph_Size, uint32_t Graph_Digit, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, int32_t Graph_Float)
	{

		int i;
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->graphic_name[2 - i] = graphname[i];
		}
		graph->graphic_tpye = UI_Graph_Float;
		graph->operate_tpye = Graph_Operate;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;

		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->start_angle = Graph_Size;
		graph->end_angle = Graph_Digit;

		graph->radius = Graph_Float & 0x3FF;
		graph->end_x = (Graph_Float >> 10) & 0x7FF;
		graph->end_y = (Graph_Float >> 21) & 0x7FF;
	}

	/************************************************绘制整型数据*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Size     字号
			Graph_Width    图形线宽
			Start_x、Start_y    开始坐标
			radius=a&0x3FF;   a为32位整型数
			end_x=(a>>10)&0x7FF;
			end_y=(a>>21)&0x7FF;
	**********************************************************************************************************/
	void UIIntDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
					 uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, int32_t Graph_Integer)
	{
		int i;
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->graphic_name[2 - i] = graphname[i];
		}
		graph->graphic_tpye = UI_Graph_Int;
		graph->operate_tpye = Graph_Operate;
		graph->layer = Graph_Layer;
		graph->color = Graph_Color;

		graph->start_angle = Graph_Size;
		graph->end_angle = 0;
		graph->width = Graph_Width;
		graph->start_x = Start_x;
		graph->start_y = Start_y;
		graph->radius = Graph_Integer & 0x3FF;
		graph->end_x = (Graph_Integer >> 10) & 0x7FF;
		graph->end_y = (Graph_Integer >> 21) & 0x7FF;
	}

	/************************************************绘制字符型数据*************************************************
	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			graphname[3]   图片名称，用于标识更改
			Graph_Operate   图片操作，见头文件
			Graph_Layer    图层0-9
			Graph_Color    图形颜色
			Graph_Size     字号
			Graph_Width    图形线宽
			Start_x、Start_y    开始坐标

	**参数：*graph Graph_Data类型变量指针，用于存放图形数据
			fmt需要显示的字符串
			此函数的实现和具体使用类似于printf函数
	**********************************************************************************************************/
	void UICharDraw(String_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer, uint32_t Graph_Color,
					uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, char *fmt, ...)
	{
		int i;
		memset(graph, 0, sizeof(String_Data_t));
		for (i = 0; i < 3 && graphname[i] != '\0'; i++)
		{
			graph->Graph_Control.graphic_name[2 - i] = graphname[i];
		}

		graph->Graph_Control.graphic_tpye = UI_Graph_Char;
		graph->Graph_Control.operate_tpye = Graph_Operate;
		graph->Graph_Control.layer = Graph_Layer;
		graph->Graph_Control.color = Graph_Color;

		graph->Graph_Control.width = Graph_Width;
		graph->Graph_Control.start_x = Start_x;
		graph->Graph_Control.start_y = Start_y;
		graph->Graph_Control.start_angle = Graph_Size;
		graph->Graph_Control.radius = 0;
		graph->Graph_Control.end_x = 0;
		graph->Graph_Control.end_y = 0;

		va_list ap;
		va_start(ap, fmt);
		vsnprintf((char *)graph->show_Data, sizeof(graph->show_Data), fmt, ap); // 使用参数列表进行格式化并输出到字符串
		va_end(ap);
		graph->Graph_Control.end_angle = strlen((const char *)graph->show_Data);
	}


// === 直接覆盖替换原来的 UIGraphRefresh ===
void UIGraphRefresh(referee_id_t *_id, Graph_Data_t *graph)
{
    UIGraphRefreshBatch(_id, graph, 1U);
}


	/************************************************UI推送字符（使更改生效）*********************************/
	void UICharRefresh(referee_id_t *_id, String_Data_t string_Data)
	{
		uint16_t data_len;
		uint16_t frame_len;
		static uint8_t buffer[200];

		if (_id == NULL)
		{
			return;
		}

		data_len = (uint16_t)(Interactive_Data_LEN_Head + UI_Operate_LEN_DrawChar);
		frame_len = (uint16_t)(LEN_HEADER + LEN_CMDID + data_len + LEN_TAIL);
		memset(buffer, 0, sizeof(buffer));

		buffer[0] = REFEREE_SOF;
		buffer[1] = (uint8_t)(data_len & 0xFFU);
		buffer[2] = (uint8_t)((data_len >> 8) & 0xFFU);
		buffer[3] = UI_Seq;
		buffer[4] = Get_CRC8_Check_Sum(buffer, LEN_CRC8, 0xFF);

		buffer[5] = (uint8_t)(ID_student_interactive & 0xFFU);
		buffer[6] = (uint8_t)((ID_student_interactive >> 8) & 0xFFU);
		buffer[7] = (uint8_t)(UI_Data_ID_DrawChar & 0xFFU);
		buffer[8] = (uint8_t)((UI_Data_ID_DrawChar >> 8) & 0xFFU);
		buffer[9] = (uint8_t)(_id->Robot_ID & 0xFFU);
		buffer[10] = (uint8_t)((_id->Robot_ID >> 8) & 0xFFU);
		buffer[11] = (uint8_t)(_id->Cilent_ID & 0xFFU);
		buffer[12] = (uint8_t)((_id->Cilent_ID >> 8) & 0xFFU);

		UI_PackGraphData15(&string_Data.Graph_Control, &buffer[13U]);
		memcpy(&buffer[13U + UI_Operate_LEN_PerDraw], string_Data.show_Data, sizeof(string_Data.show_Data));

		Append_CRC16_Check_Sum(buffer, frame_len);
		RefereeSend(buffer, frame_len);
		UI_Seq++;
	}

void UISentryCommandSend(referee_id_t *_id, uint32_t command_value)
{
    typedef struct
    {
        xFrameHeader FrameHeader;
        uint16_t CmdID;
        ext_student_interactive_header_data_t datahead;
        uint32_t command_data;
        uint16_t frametail;
    } UI_SentryCmd_t;

    static UI_SentryCmd_t packet;
    uint8_t temp_datalength = Interactive_Data_LEN_Head + 4U;

    if (_id == NULL)
    {
        return;
    }

    packet.FrameHeader.SOF = REFEREE_SOF;
    packet.FrameHeader.DataLength = temp_datalength;
    packet.FrameHeader.Seq = UI_Seq;
    packet.FrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&packet, LEN_CRC8, 0xFF);
    packet.CmdID = ID_student_interactive;

    packet.datahead.data_cmd_id = UI_Data_ID_SentryCmd;
    packet.datahead.receiver_ID = _id->Cilent_ID;
    packet.datahead.sender_ID = _id->Robot_ID;
    packet.command_data = command_value;

    packet.frametail = Get_CRC16_Check_Sum((uint8_t *)&packet, LEN_HEADER + LEN_CMDID + temp_datalength, 0xFFFF);
    RefereeSend((uint8_t *)&packet, LEN_HEADER + LEN_CMDID + temp_datalength + LEN_TAIL);
    UI_Seq++;
}

void UIRadarCommandSend(referee_id_t *_id, uint8_t command_value)
{
    typedef struct
    {
        xFrameHeader FrameHeader;
        uint16_t CmdID;
        ext_student_interactive_header_data_t datahead;
        uint8_t command_data;
        uint16_t frametail;
    } UI_RadarCmd_t;

    static UI_RadarCmd_t packet;
    uint8_t temp_datalength = Interactive_Data_LEN_Head + 1U;

    if (_id == NULL)
    {
        return;
    }

    packet.FrameHeader.SOF = REFEREE_SOF;
    packet.FrameHeader.DataLength = temp_datalength;
    packet.FrameHeader.Seq = UI_Seq;
    packet.FrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&packet, LEN_CRC8, 0xFF);
    packet.CmdID = ID_student_interactive;

    packet.datahead.data_cmd_id = UI_Data_ID_RadarCmd;
    packet.datahead.receiver_ID = _id->Cilent_ID;
    packet.datahead.sender_ID = _id->Robot_ID;
    packet.command_data = command_value;

    packet.frametail = Get_CRC16_Check_Sum((uint8_t *)&packet, LEN_HEADER + LEN_CMDID + temp_datalength, 0xFFFF);
    RefereeSend((uint8_t *)&packet, LEN_HEADER + LEN_CMDID + temp_datalength + LEN_TAIL);
    UI_Seq++;
}
