/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : INS_Task.h
  * @brief          : INS task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef INS_TASK_H
#define INS_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"

/* INS 安装/输出映射：保留现有索引，不在参数归位阶段改变坐标或单位。 */
#define IMU_ANGLE_INDEX_PITCH 2U
#define IMU_ANGLE_INDEX_YAW 0U
#define IMU_ANGLE_INDEX_ROLL 1U
#define IMU_GYRO_INDEX_PITCH 0U
#define IMU_GYRO_INDEX_YAW 2U
#define IMU_GYRO_INDEX_ROLL 1U

typedef struct
{
	float q[4];     // 对外顺序 w/x/y/z；保留当前 EKF 输出的 x/y 交换，坐标约定待实测。
	float Gyro[3];  // deg/s，按 IMU_GYRO_INDEX_* 访问。
	float Accel[3]; // m/s^2，当前传感器轴序的低通结果。
	float Roll;    // 以下四项单位 deg，YawTotalAngle 为累计角度。
	float Pitch;
	float Yaw;
	float YawTotalAngle;
	float RollRad; // 以下四项单位 rad，YawTotalAngleRad 为累计角度。
	float PitchRad;
	float YawRad;
	float YawTotalAngleRad;
} attitude_t; // 最终解算得到的角度,以及yaw转动的总角度(方便多圈控制)

/**
 * @brief 获取地址稳定的姿态输出，供云台绑定反馈并读取；不执行初始化。
 * @note 实际算法初始化仍在 INS_Task 启动时执行，首轮更新前数据为零。
 *       返回可写指针仅为兼容现有电机 float* 反馈接口，消费者不得修改。
 *       这是实时共享数据，不保证多字段快照一致性；就绪/快照机制留待后续测试。
 */
attitude_t *INS_GetOutput(void);
void INS_Task(void const * argument);

#endif //INS_TASK_H
