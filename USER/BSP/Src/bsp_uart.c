/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.c
  * @brief          : bsp uart functions 
  * @author         : GrassFan Wang
  * @date           : 2025/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to init the  BSP_USART_Init functions
  ******************************************************************************
  */
/* USER CODE END Header */

#include "bsp_uart.h"
#include "usart.h"
#include "Remote_Control_COD.h"
#include "Referee_System.h"
#include "VT03.h"
#include "cmsis_os.h"
#include "controller.h"
#include "Referee_Task.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define PID_AUTOTUNE_RX_DMA_BUF_LEN 128U
#define PID_AUTOTUNE_RX_BUF_LEN 96U

__attribute__((section (".AXI_SRAM"), aligned(32)))
static uint8_t PID_AutoTune_MultiRx_Buf[2][PID_AUTOTUNE_RX_DMA_BUF_LEN];

/**
 * @brief ����ϵͳ���ݷ��ͺ��� (������Ĺ���)
 * @param send   Ҫ���͵������׵�ַ
 * @param tx_len ���ͳ���
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	uint16_t cmd_id = 0U;
	uint16_t sub_cmd_id = 0U;
	uint32_t now_ms;
	uint32_t min_interval_ms = 0U;
	static uint32_t last_tx_0301_ms = 0U;
	static uint32_t last_tx_0310_ms = 0U;
	static uint32_t last_tx_0311_ms = 0U;
	static uint32_t last_tx_other_ms = 0U;

	if ((send == NULL) || (tx_len < 7U))
	{
		return;
	}

	cmd_id = (uint16_t)((send[6] << 8) | send[5]);
	if (tx_len >= 9U)
	{
		sub_cmd_id = (uint16_t)((send[8] << 8) | send[7]);
	}

	/* Protocol-aware throttle to avoid global blocking delay. */
	if (cmd_id == 0x0301U)
	{
		(void)sub_cmd_id;
		min_interval_ms = 33U; /* 30Hz upper bound */
	}
	else if (cmd_id == 0x0310U)
	{
		min_interval_ms = 20U; /* 50Hz upper bound */
	}
	else if (cmd_id == 0x0311U)
	{
		min_interval_ms = 14U; /* about 71Hz, conservative for 75Hz */
	}
	else
	{
		min_interval_ms = 2U;
	}

	now_ms = HAL_GetTick();
	if (cmd_id == 0x0301U)
	{
		if ((now_ms - last_tx_0301_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_0301_ms = now_ms;
	}
	else if (cmd_id == 0x0310U)
	{
		if ((now_ms - last_tx_0310_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_0310_ms = now_ms;
	}
	else if (cmd_id == 0x0311U)
	{
		if ((now_ms - last_tx_0311_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_0311_ms = now_ms;
	}
	else
	{
		if ((now_ms - last_tx_other_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_other_ms = now_ms;
	}

	/* Cache latest outgoing frame bytes for debugger watch window. */
	g_referee_ui_debug.last_tx_cmd_id = cmd_id;
	g_referee_ui_debug.last_tx_sub_cmd_id = sub_cmd_id;
	g_referee_ui_debug.last_tx_len = tx_len;
	memset(g_referee_ui_debug.last_tx_raw, 0, sizeof(g_referee_ui_debug.last_tx_raw));
	{
		uint16_t copy_len = (tx_len < (uint16_t)sizeof(g_referee_ui_debug.last_tx_raw)) ? tx_len : (uint16_t)sizeof(g_referee_ui_debug.last_tx_raw);
		memcpy(g_referee_ui_debug.last_tx_raw, send, copy_len);
	}

	HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, send, tx_len, 1000);

	if (status != HAL_OK) {
		__NOP();
	}
}



void USART_Vofa_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3){
 
    __attribute__((section (".AXI_SRAM")))  static uint8_t Rx_Buf[16];

		uint8_t *SendValue1_Pointer,*SendValue2_Pointer,*SendValue3_Pointer;

		SendValue1_Pointer = (uint8_t *)&SendValue1;
		SendValue2_Pointer = (uint8_t *)&SendValue2;
		SendValue3_Pointer = (uint8_t *)&SendValue3;


		Rx_Buf[0] =  *SendValue1_Pointer;
		Rx_Buf[1] =  *(SendValue1_Pointer + 1);
		Rx_Buf[2] =  *(SendValue1_Pointer + 2);
		Rx_Buf[3] =  *(SendValue1_Pointer + 3);
		Rx_Buf[4] =  *SendValue2_Pointer;
		Rx_Buf[5] =  *(SendValue2_Pointer + 1);
		Rx_Buf[6] =  *(SendValue2_Pointer + 2);
		Rx_Buf[7] =  *(SendValue2_Pointer + 3);
		Rx_Buf[8] =  *SendValue3_Pointer;
		Rx_Buf[9] =  *(SendValue3_Pointer + 1);
		Rx_Buf[10] = *(SendValue3_Pointer + 2);
		Rx_Buf[11] = *(SendValue3_Pointer + 3);
		Rx_Buf[12] =  0x00;
		Rx_Buf[13] =  0x00;
		Rx_Buf[14] =  0x80;
		Rx_Buf[15] =  0x7F;
		HAL_UART_Transmit_DMA(&huart7,Rx_Buf,sizeof(Rx_Buf));
	

}

void USART_PID_AutoTune_Transmit(uint32_t timestamp_ms,
                                 float setpoint,
                                 float input_value,
                                 float pwm_output,
                                 float error,
                                 float angle_kp,
                                 float angle_ki,
                                 float angle_kd,
                                 float speed_kp,
                                 float speed_ki,
                                 float speed_kd)
{
    char tx_buf[160];
    int len = snprintf(tx_buf,
                       sizeof(tx_buf),
                       "%lu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                       (unsigned long)timestamp_ms,
                       (double)setpoint,
                       (double)input_value,
                       (double)pwm_output,
                       (double)error,
                       (double)angle_kp,
                       (double)angle_ki,
                       (double)angle_kd,
                       (double)speed_kp,
                       (double)speed_ki,
                       (double)speed_kd);

    if (len <= 0)
    {
        return;
    }

    if (len >= (int)sizeof(tx_buf))
    {
        len = sizeof(tx_buf) - 1;
        tx_buf[len - 1] = '\n';
    }

    HAL_UART_Transmit(&huart10, (uint8_t *)tx_buf, (uint16_t)len, 10);
}

static PIDInstance *g_primary_pid = NULL;
static PIDInstance *g_secondary_pid = NULL;
USART_PID_AutoTune_State_t g_pid_autotune_state;
static char g_pid_autotune_rx_buf[PID_AUTOTUNE_RX_BUF_LEN];
static uint16_t g_pid_autotune_rx_len = 0U;
static uint8_t g_pid_autotune_rx_overflow = 0U;

static void USART_PID_AutoTune_ClearPidState(PIDInstance *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;
    pid->Ref = 0.0f;
    pid->dt = 0.0f;
    pid->ERRORHandler.ERRORCount = 0U;
    pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
    DWT_GetDeltaT(&pid->DWT_CNT);
}

static uint8_t USART_PID_AutoTune_ParseTriple(const char *params,
                                              PID_AutoTune_Gains_t *gains)
{
    const char *p_ptr;
    const char *i_ptr;
    const char *d_ptr;

    if ((params == NULL) || (gains == NULL))
    {
        return 0U;
    }

    p_ptr = strstr(params, "P:");
    i_ptr = strstr(params, "I:");
    d_ptr = strstr(params, "D:");
    if ((p_ptr == NULL) || (i_ptr == NULL) || (d_ptr == NULL))
    {
        return 0U;
    }

    gains->p = strtof(p_ptr + 2, NULL);
    gains->i = strtof(i_ptr + 2, NULL);
    gains->d = strtof(d_ptr + 2, NULL);
    return 1U;
}

static void USART_PID_AutoTune_ReplyLine(const char *line)
{
    if (line == NULL)
    {
        return;
    }

    HAL_UART_Transmit(&huart10, (uint8_t *)line, (uint16_t)strlen(line), 20);
}

static void USART_PID_AutoTune_HandleLine(const char *line)
{
    PID_AutoTune_Gains_t gains;
    char reply_buf[128];

    if ((line == NULL) || (line[0] == '\0'))
    {
        return;
    }

    if (strcmp(line, "STATUS") == 0)
    {
        g_pid_autotune_state.status_requested = 1U;
        USART_PID_AutoTune_SendStatus();
        return;
    }

    if (strncmp(line, "SET2 ", 5) == 0)
    {
        if (USART_PID_AutoTune_ParseTriple(line + 5, &gains) == 0U)
        {
            USART_PID_AutoTune_ReplyLine("# ERROR: SET2 format invalid\n");
            return;
        }

        g_pid_autotune_state.secondary_pid = gains;
        g_pid_autotune_state.secondary_updated = 1U;

        if (g_secondary_pid != NULL)
        {
            g_secondary_pid->Kp = gains.p;
            g_secondary_pid->Ki = gains.i;
            g_secondary_pid->Kd = gains.d;
            USART_PID_AutoTune_ClearPidState(g_secondary_pid);
        }

        snprintf(reply_buf,
                 sizeof(reply_buf),
                 "# PID2 Updated: P=%.3f I=%.3f D=%.3f\n",
                 (double)gains.p,
                 (double)gains.i,
                 (double)gains.d);
        USART_PID_AutoTune_ReplyLine(reply_buf);
        return;
    }

    if (strncmp(line, "SET ", 4) == 0)
    {
        if (USART_PID_AutoTune_ParseTriple(line + 4, &gains) == 0U)
        {
            USART_PID_AutoTune_ReplyLine("# ERROR: SET format invalid\n");
            return;
        }

        g_pid_autotune_state.primary_pid = gains;
        g_pid_autotune_state.primary_updated = 1U;

        if (g_primary_pid != NULL)
        {
            g_primary_pid->Kp = gains.p;
            g_primary_pid->Ki = gains.i;
            g_primary_pid->Kd = gains.d;
            USART_PID_AutoTune_ClearPidState(g_primary_pid);
        }

        snprintf(reply_buf,
                 sizeof(reply_buf),
                 "# PID Updated: P=%.3f I=%.3f D=%.3f\n",
                 (double)gains.p,
                 (double)gains.i,
                 (double)gains.d);
        USART_PID_AutoTune_ReplyLine(reply_buf);
        return;
    }

    USART_PID_AutoTune_ReplyLine("# ERROR: unsupported command\n");
}

void USART_PID_AutoTune_BindPrimaryPID(void *pid)
{
    g_primary_pid = (PIDInstance *)pid;
    if (g_primary_pid != NULL)
    {
        g_pid_autotune_state.primary_pid.p = g_primary_pid->Kp;
        g_pid_autotune_state.primary_pid.i = g_primary_pid->Ki;
        g_pid_autotune_state.primary_pid.d = g_primary_pid->Kd;
    }
}

void USART_PID_AutoTune_BindSecondaryPID(void *pid)
{
    g_secondary_pid = (PIDInstance *)pid;
    if (g_secondary_pid != NULL)
    {
        g_pid_autotune_state.secondary_pid.p = g_secondary_pid->Kp;
        g_pid_autotune_state.secondary_pid.i = g_secondary_pid->Ki;
        g_pid_autotune_state.secondary_pid.d = g_secondary_pid->Kd;
    }
}

void USART_PID_AutoTune_ResetRxParser(void)
{
    g_pid_autotune_rx_len = 0U;
    g_pid_autotune_rx_overflow = 0U;
    memset(g_pid_autotune_rx_buf, 0, sizeof(g_pid_autotune_rx_buf));
}

void USART_PID_AutoTune_ProcessByte(uint8_t byte)
{
    if (byte == '\r')
    {
        return;
    }

    if (byte != '\n')
    {
        if (g_pid_autotune_rx_overflow == 0U)
        {
            if (g_pid_autotune_rx_len < (PID_AUTOTUNE_RX_BUF_LEN - 1U))
            {
                g_pid_autotune_rx_buf[g_pid_autotune_rx_len++] = (char)byte;
            }
            else
            {
                g_pid_autotune_rx_overflow = 1U;
            }
        }
        return;
    }

    if (g_pid_autotune_rx_overflow != 0U)
    {
        USART_PID_AutoTune_ReplyLine("# ERROR: command too long\n");
        USART_PID_AutoTune_ResetRxParser();
        return;
    }

    g_pid_autotune_rx_buf[g_pid_autotune_rx_len] = '\0';
    USART_PID_AutoTune_HandleLine(g_pid_autotune_rx_buf);
    USART_PID_AutoTune_ResetRxParser();
}

void USART_PID_AutoTune_ProcessBuffer(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if (data == NULL)
    {
        return;
    }

    for (i = 0U; i < len; ++i)
    {
        USART_PID_AutoTune_ProcessByte(data[i]);
    }
}

void USART_PID_AutoTune_SendStatus(void)
{
    char reply_buf[160];

    if (g_primary_pid != NULL)
    {
        g_pid_autotune_state.primary_pid.p = g_primary_pid->Kp;
        g_pid_autotune_state.primary_pid.i = g_primary_pid->Ki;
        g_pid_autotune_state.primary_pid.d = g_primary_pid->Kd;
    }

    if (g_secondary_pid != NULL)
    {
        g_pid_autotune_state.secondary_pid.p = g_secondary_pid->Kp;
        g_pid_autotune_state.secondary_pid.i = g_secondary_pid->Ki;
        g_pid_autotune_state.secondary_pid.d = g_secondary_pid->Kd;
    }

    snprintf(reply_buf,
             sizeof(reply_buf),
             "# STATUS: P=%.3f I=%.3f D=%.3f P2=%.3f I2=%.3f D2=%.3f\n",
             (double)g_pid_autotune_state.primary_pid.p,
             (double)g_pid_autotune_state.primary_pid.i,
             (double)g_pid_autotune_state.primary_pid.d,
             (double)g_pid_autotune_state.secondary_pid.p,
             (double)g_pid_autotune_state.secondary_pid.i,
             (double)g_pid_autotune_state.secondary_pid.d);
    USART_PID_AutoTune_ReplyLine(reply_buf);
}

const USART_PID_AutoTune_State_t *USART_PID_AutoTune_GetState(void)
{
    return &g_pid_autotune_state;
}

static void USER_USART5_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USER_USART3_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *, uint32_t *, uint32_t *, uint32_t );


/**
  * @brief  Configures the USART.
  * @param  None
  * @retval None
  */
void BSP_USART_Init(void){

	USART_RxDMA_MultiBuffer_Init(&huart1,(uint32_t *)Referee_System_Info_MultiRx_Buf[0],(uint32_t *)Referee_System_Info_MultiRx_Buf[1],REFEREE_RXFRAME_LENGTH);
	
	USART_RxDMA_MultiBuffer_Init(&huart7, (uint32_t *)VT03_MultiRx_Buf[0], (uint32_t *)VT03_MultiRx_Buf[1], VT03_RX_BUF_NUM);
	
	USART_RxDMA_MultiBuffer_Init(&huart5,(uint32_t *)SBUS_MultiRx_Buf[0],(uint32_t *)SBUS_MultiRx_Buf[1],SBUS_RX_BUF_NUM);

	USART_RxDMA_MultiBuffer_Init(&huart10,
	                             (uint32_t *)PID_AutoTune_MultiRx_Buf[0],
	                             (uint32_t *)PID_AutoTune_MultiRx_Buf[1],
	                             PID_AUTOTUNE_RX_DMA_BUF_LEN);

}

/**
  * @brief  Init the multi_buffer DMA Transfer with interrupt enabled.
  * @param  huart       pointer to a UART_HandleTypeDef structure that contains
  *                     the configuration information for the specified USART Stream.  
  * @param  SrcAddress pointer to The source memory Buffer address
  * @param  DstAddress pointer to The destination memory Buffer address
  * @param  SecondMemAddress pointer to The second memory Buffer address in case of multi buffer Transfer  
  * @param  DataLength The length of data to be transferred from source to destination
  * @retval none
  */
static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength){

 huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

 huart->RxXferSize    = DataLength;

 SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);

 __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 
		
  do{
      __HAL_DMA_DISABLE(huart->hdmarx);
  }while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);

  /* Configure the source memory Buffer address  */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;

  /* Configure the destination memory Buffer address */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)DstAddress;

  /* Configure DMA Stream destination address */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)SecondMemAddress;

  /* Configure the length of data to be transferred from source to destination */
  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = DataLength;

  /* Enable double memory buffer */
  SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);

  /* Enable DMA */
  __HAL_DMA_ENABLE(huart->hdmarx);	
	
	
}



/**
  * @brief  USER USART5 Reception Event Callback.(SBUS remote_ctrl)
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART5_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

    /* Current memory buffer used is Memory 0 */
			if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
			{
					/* Disable DMA */
					__HAL_DMA_DISABLE(huart->hdmarx);
                    while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);
					
					/* Switch Memory 0 to Memory 1*/
					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
					
				  /* Reset the receive count */
					__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);

				  /* Juge whether size is equal to the length of the received data */
					if(Size == SBUS_RX_BUF_NUM)
					{
						
						SCB_InvalidateDCache_by_Addr((uint32_t *)SBUS_MultiRx_Buf[0], 32);
						/* Memory 0 data update to remote_ctrl*/
						SBUS_TO_RC(SBUS_MultiRx_Buf[0],&remote_ctrl);
					
					}
                    __HAL_DMA_ENABLE(huart->hdmarx);
					
			}
			/* Current memory buffer used is Memory 1 */
			else{
					/* Disable DMA */
					__HAL_DMA_DISABLE(huart->hdmarx);
                    while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);
				 
				  /* Switch Memory 1 to Memory 0*/
					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
				
					/* Reset the receive count */
					__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);

					if(Size == SBUS_RX_BUF_NUM)
					{
						SCB_InvalidateDCache_by_Addr((uint32_t *)SBUS_MultiRx_Buf[1], 32);
						/* Memory 1 to data update to remote_ctrl*/
						SBUS_TO_RC(SBUS_MultiRx_Buf[1],&remote_ctrl);
					}
                    __HAL_DMA_ENABLE(huart->hdmarx);
					
			}
			
}



static void USER_USART1_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){
  uint8_t *rx_buf;
  if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
	{
          rx_buf = Referee_System_Info_MultiRx_Buf[1];
					__HAL_DMA_DISABLE(huart->hdmarx);
                    while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);

					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;

			  if(Size > 0U){

						SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 160);

						Referee_System_Frame_Update(rx_buf, Size);
      }
      __HAL_DMA_SET_COUNTER(huart->hdmarx,REFEREE_RXFRAME_LENGTH);
	}
	else
	{
        rx_buf = Referee_System_Info_MultiRx_Buf[0];
				__HAL_DMA_DISABLE(huart->hdmarx);
                while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);

				((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);

	    if(Size > 0U){

						SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 160);

						Referee_System_Frame_Update(rx_buf, Size);
      }
      __HAL_DMA_SET_COUNTER(huart->hdmarx,REFEREE_RXFRAME_LENGTH);
	}
}

/**
 * @brief  USER UART7 Reception Event Callback.(VT03 Remote Control)
 */
static void USER_UART7_RxHandler(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint8_t *rx_buf;

    /* Current memory buffer used is Memory 0 */
    if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
    {
        rx_buf = VT03_MultiRx_Buf[1];
        __HAL_DMA_DISABLE(huart->hdmarx);
        while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
        __HAL_DMA_SET_COUNTER(huart->hdmarx, VT03_RX_BUF_NUM);

        if(Size == VT03_RX_BUF_NUM)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 32); 
            VT03_Parse(rx_buf);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
    /* Current memory buffer used is Memory 1 */
    else
    {
        rx_buf = VT03_MultiRx_Buf[0];
        __HAL_DMA_DISABLE(huart->hdmarx);
        while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
        __HAL_DMA_SET_COUNTER(huart->hdmarx, VT03_RX_BUF_NUM);

        if(Size == VT03_RX_BUF_NUM)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 32);
            VT03_Parse(rx_buf);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
}


/**
  * @brief  USER USART10 Reception Event Callback.
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART10_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){
    if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
    {
        __HAL_DMA_DISABLE(huart->hdmarx);
        while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
        __HAL_DMA_SET_COUNTER(huart->hdmarx, PID_AUTOTUNE_RX_DMA_BUF_LEN);

        if ((Size > 0U) && (Size <= PID_AUTOTUNE_RX_DMA_BUF_LEN))
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)PID_AutoTune_MultiRx_Buf[0], PID_AUTOTUNE_RX_DMA_BUF_LEN);
            USART_PID_AutoTune_ProcessBuffer(PID_AutoTune_MultiRx_Buf[0], Size);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
    else
    {
        __HAL_DMA_DISABLE(huart->hdmarx);
        while((((DMA_Stream_TypeDef   *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN) != RESET);
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
        __HAL_DMA_SET_COUNTER(huart->hdmarx, PID_AUTOTUNE_RX_DMA_BUF_LEN);

        if ((Size > 0U) && (Size <= PID_AUTOTUNE_RX_DMA_BUF_LEN))
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)PID_AutoTune_MultiRx_Buf[1], PID_AUTOTUNE_RX_DMA_BUF_LEN);
            USART_PID_AutoTune_ProcessBuffer(PID_AutoTune_MultiRx_Buf[1], Size);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
}

/**
  * @brief  USER USART3 Reception Event Callback.
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART3_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

	
}

/**
  * @brief  USER USART2 Reception Event Callback.
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

	
}

/**
  * @brief  Reception Event Callback (Rx event notification called after use of advanced reception service).
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{
	 if(huart == &huart5){
	
		  USER_USART5_RxHandler(huart,Size);
			
	 } 
	 
	 if(huart == &huart1){
	 
      USER_USART1_RxHandler(huart,Size);
			
	 }
	 if(huart == &huart7){
		 
        USER_UART7_RxHandler(huart, Size);
		 
    }

	 if(huart == &huart10){

        USER_USART10_RxHandler(huart, Size);

    }
	
   huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
	
  /* Enalbe IDLE interrupt */
  __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
	
  /* Enable the DMA transfer for the receiver request */
  SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
	
  /* Enable DMA */
  __HAL_DMA_ENABLE(huart->hdmarx);
}


