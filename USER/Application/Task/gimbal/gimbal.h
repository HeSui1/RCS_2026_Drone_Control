#ifndef GIMBAL_H
#define GIMBAL_H


#include "dm_motor.h"
#include "math_utils.h"
#include "INS_Task.h"

/* 云台对外契约由模块拥有，Control 与其他消费者直接包含本头。 */
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 失能模式
    GIMBAL_FREE_MODE,      // 保留的自由模式；当前实现同样使用 IMU 反馈
    GIMBAL_GYRO_MODE,      // IMU 反馈模式
} gimbal_mode_e;

/* 保持原消息字段、顺序和 1 字节打包，不扩散到其他类型。 */
#pragma pack(push, 1)
typedef struct
{
    float yaw;
    float pitch;
    float yaw_vel;
    float yaw_acc;
    float pitch_vel;
    float pitch_acc;
    float chassis_rotate_wz;
    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;
#pragma pack(pop)

/* 云台有效机械目标限位，单位 rad；Control 使用同一定义，数值保持原 +22/-18 度。 */
#define GIMBAL_PITCH_MAX_RAD (22.0f * DegreesToRadians)
#define GIMBAL_PITCH_MIN_RAD (-18.0f * DegreesToRadians)

/* 旧云台/底盘对齐配置：偏角输出当前停用，保留已有条件编译行为，不作为有效归中功能。 */
#define YAW_CHASSIS_ALIGN_ECD 2711
#define YAW_ECD_GREATER_THAN_4096 0

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();


extern DM_Motor_Info_Typedef *pitch_dm_motor;
extern volatile float gimbal_yaw_vel_ff_gain;
extern volatile float gimbal_yaw_acc_ff_gain;
extern volatile float gimbal_pitch_vel_ff_gain;
extern volatile float gimbal_pitch_acc_ff_gain;

#endif // GIMBAL_H
