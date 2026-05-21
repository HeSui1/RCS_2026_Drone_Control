#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "INS_Task.h"
#include "message_center.h"
#include "general_def.h"
#include "bsp_uart.h"
#include "Config.h"
#include "Minipc.h"
attitude_t *gimba_IMU_data; // 云台IMU数据
DJIMotorInstance *yaw_motor;

DM_Motor_Info_Typedef *pitch_dm_motor;

Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
float pitch_target_rad =0;
static float yaw_target_vel_ff_deg = 0.0f;
static float yaw_target_acc_ff_deg = 0.0f;
volatile float gimbal_yaw_vel_ff_gain = 1.f;
volatile float gimbal_yaw_acc_ff_gain = 0.f;
volatile float gimbal_pitch_vel_ff_gain = 1.f;
volatile float gimbal_pitch_acc_ff_gain = 0.f;

#define GIMBAL_PID_PROFILE_A 0U
#define GIMBAL_PID_PROFILE_B 1U
#define GIMBAL_PID_PROFILE_SELECT GIMBAL_PID_PROFILE_A

static const PID_Init_Config_s gimbal_yaw_angle_pid_profiles[2] = {
    [GIMBAL_PID_PROFILE_A] = {
        .Kp = 25.0f,
        .Ki = 0.0f,
        .Kd = 0.03f,
        .DeadBand = 0.1f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 150.0f,
        .MaxOut = 500.0f,
    },
    [GIMBAL_PID_PROFILE_B] = {
        .Kp = 18.0f,
        .Ki = 0.0f,
        .Kd = 0.03f,
        .DeadBand = 0.1f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 120.0f,
        .MaxOut = 400.0f,
    },
};

static const PID_Init_Config_s gimbal_yaw_speed_pid_profiles[2] = {
    [GIMBAL_PID_PROFILE_A] = {
        .Kp = 70.0f,
        .Ki = 100.0f,
        .Kd = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 3500.0f,
        .MaxOut = 12500.0f,
        .DeadBand = 0.0f,
    },
    [GIMBAL_PID_PROFILE_B] = {
        .Kp = 70.0f,
        .Ki = 100.0f,
        .Kd = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 3500.0f,
        .MaxOut = 12500.0f,
        .DeadBand = 0.0f,
    },
};

static const PID_Init_Config_s gimbal_pitch_angle_pid_profiles[2] = {
    [GIMBAL_PID_PROFILE_A] = {
        .Kp = 18.0f,
        .Ki = 0.03f,
        .Kd = 0.03f,
        .MaxOut = 120.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 20.0f,
        .DeadBand = 0.01f,
    },
    [GIMBAL_PID_PROFILE_B] = {
        .Kp = 18.0f,
        .Ki = 0.03f,
        .Kd = 0.03f,
        .MaxOut = 120.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 15.0f,
        .DeadBand = 0.001f,
    },
};

static const PID_Init_Config_s gimbal_pitch_speed_pid_profiles[2] = {
    [GIMBAL_PID_PROFILE_A] = {
        .Kp = 0.024f,
        .Ki = 0.8f,
        .Kd = 0.0f,
        .MaxOut = 2.8f,
        .DeadBand = 0.1f,
        .IntegralLimit = 3.0f,
        .Improve = PID_Integral_Limit | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral,
        .CoefA = 5.0f,
        .CoefB = 1.0f,
    },
    [GIMBAL_PID_PROFILE_B] = {
        .Kp = 0.025f,
        .Ki = 0.06f,
        .Kd = 0.0f,
        .MaxOut = 2.8f,
        .DeadBand = 0.1f,
        .IntegralLimit = 2.0f,
        .Improve = PID_Integral_Limit | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_DerivativeFilter,
      .Output_LPF_RC = 0.01f,  
			.CoefA = 5.0f,
        .CoefB = 1.0f,

    },
};

extern GimbalToVision_t gimbal_tx_data;

void Update_Gimbal_To_Vision_Packet(void) {

    gimbal_tx_data.q[0] = gimba_IMU_data->q[0]; // w
    gimbal_tx_data.q[1] = gimba_IMU_data->q[1]; // x
    gimbal_tx_data.q[2] = gimba_IMU_data->q[2]; // y
    gimbal_tx_data.q[3] = gimba_IMU_data->q[3]; // z

    gimbal_tx_data.yaw   = gimba_IMU_data->Yaw;
    gimbal_tx_data.pitch = gimba_IMU_data->Pitch;

    gimbal_tx_data.yaw_vel   = gimba_IMU_data->Gyro[IMU_GYRO_INDEX_YAW];
    gimbal_tx_data.pitch_vel = gimba_IMU_data->Gyro[IMU_GYRO_INDEX_PITCH];


    // 【注意】: 视觉需要的 mode 是 (0: 空闲, 1: 自瞄, 2: 小符, 3: 大符)

    gimbal_tx_data.mode = 1;

    gimbal_tx_data.bullet_speed = 25.0f; 
    gimbal_tx_data.bullet_count = 0;     

    MiniPC_Transmit_Info();
}

void GimbalInit()
{   
    const uint8_t pid_profile = GIMBAL_PID_PROFILE_SELECT;
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hfdcan3,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
						.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,

        },
        .motor_type = GM6020};
    yaw_config.controller_param_init_config.angle_PID = gimbal_yaw_angle_pid_profiles[pid_profile];
    yaw_config.controller_param_init_config.speed_PID = gimbal_yaw_speed_pid_profiles[pid_profile];

    yaw_motor = DJIMotorInit(&yaw_config);
    yaw_motor->motor_controller.speed_feedforward_ptr = &yaw_target_vel_ff_deg;
    yaw_motor->motor_controller.current_feedforward_ptr = &yaw_target_acc_ff_deg;
				

			DM_Motor_Init_Config_s dm_pitch_config = {
					.motor_type = DM3507,
					.control_mode = MIT,
					.param_limits = {
							.P_MAX = 12.566f, 
							.V_MAX = 50.0f,   
							.T_MAX = 3.0f,    
					},
					.can_init_config = {
							.can_handle = &hfdcan1,   
							.tx_id = 0x02,            
							.rx_id = 0x02,            
					},
					// --- 绑定反馈来源 ---
					.angle_feedback_ptr = &gimba_IMU_data->Pitch,
					.speed_feedback_ptr = &gimba_IMU_data->Gyro[IMU_GYRO_INDEX_PITCH],
                    .speed_feedback_lpf_alpha = 0.45f,
					
			};	
    dm_pitch_config.angle_pid_config = gimbal_pitch_angle_pid_profiles[pid_profile];
    dm_pitch_config.speed_pid_config = gimbal_pitch_speed_pid_profiles[pid_profile];
			pitch_dm_motor = DM_Motor_Init(&dm_pitch_config);
				
			gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
			gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
		}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
	// 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
		pitch_target_rad = gimbal_cmd_recv.pitch;
  float yaw_target_deg = gimbal_cmd_recv.yaw * RadiansToDegrees;
  float pitch_target_deg = gimbal_cmd_recv.pitch * RadiansToDegrees;
  // 前馈增益先保守起步，后续可在调试中逐步放大观察效果。
  yaw_target_vel_ff_deg = gimbal_cmd_recv.yaw_vel * RadiansToDegrees * gimbal_yaw_vel_ff_gain;
  yaw_target_acc_ff_deg = gimbal_cmd_recv.yaw_acc * RadiansToDegrees * gimbal_yaw_acc_ff_gain;
  float pitch_target_vel_ff_deg = gimbal_cmd_recv.pitch_vel * RadiansToDegrees * gimbal_pitch_vel_ff_gain;
  float pitch_target_torque_ff = gimbal_cmd_recv.pitch_acc * RadiansToDegrees * gimbal_pitch_acc_ff_gain;


    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);

		    if (pitch_dm_motor->Data.State == 1) {
            DM_Motor_Command(pitch_dm_motor, Motor_Disable);
        }

        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DJIMotorEnable(yaw_motor);

        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        yaw_motor->motor_settings.feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD;

        DJIMotorSetRef(yaw_motor, yaw_target_deg); // 控制链统一使用rad，到电机层再转换为deg

        if (pitch_dm_motor->Data.State != 1) {
            
            DM_Motor_Command(pitch_dm_motor, Motor_Enable);
        } else {

            //DM_Motor_Set_PosVel_Target(pitch_dm_motor, pitch_target_rad, 0.5f);
						DM_Motor_Set_Target_Feedforward(pitch_dm_motor, pitch_target_vel_ff_deg, pitch_target_torque_ff);
						DM_Motor_Set_Target_Angle(pitch_dm_motor, pitch_target_deg);
				}
        break;
				
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
			
			  DJIMotorEnable(yaw_motor);	

						
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        yaw_motor->motor_settings.feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD;


        DJIMotorSetRef(yaw_motor, yaw_target_deg); // 控制链统一使用rad，到电机层再转换为deg


        if (pitch_dm_motor->Data.State != 1) {
            
            DM_Motor_Command(pitch_dm_motor, Motor_Enable);
        } else {
            //DM_Motor_Set_PosVel_Target(pitch_dm_motor, pitch_target_rad, 0.5f);
						DM_Motor_Set_Target_Feedforward(pitch_dm_motor, pitch_target_vel_ff_deg, pitch_target_torque_ff);
						DM_Motor_Set_Target_Angle(pitch_dm_motor, pitch_target_deg);
        }
		
        break;
    default:
        break;
    }



    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;

    USART_Vofa_Justfloat_Transmit(gimbal_cmd_recv.pitch, 
                                  gimba_IMU_data->PitchRad, 
                                  pitch_dm_motor->Data.Velocity);
    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
		
		Update_Gimbal_To_Vision_Packet();
		
}
