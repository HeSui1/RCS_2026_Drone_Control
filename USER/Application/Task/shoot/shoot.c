#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "bsp_uart.h"

#include "ramp.h"
#include <stdlib.h>

#define LOADER_AUTOSTEP_TEST_ENABLE 0
#define LOADER_AUTOSTEP_PERIOD_MS 1500U
#define LOADER_AUTOSTEP_BULLET_COUNT 1.0f
#define FRICTION_FIXED_TARGET_SPEED 37000.0f
#define FRICTION_RAMP_STEP 4.0f

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

Publisher_t *shoot_pub;
Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
Subscriber_t *shoot_sub;
Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;
static uint8_t last_load_mode = LOAD_STOP;    // 记录上一次的拨弹模式，用于检测边沿
float loader_target_angle = 0;         // 记录拨盘的绝对目标角度
static uint32_t last_loader_pid_upload_ms = 0;
static uint8_t loader_autostep_initialized = 0;
static uint32_t next_loader_autostep_ms = 0;
static uint8_t loader_target_initialized = 0;
static uint32_t last_loader_ctrl_ms = 0;

static float LoaderGetSingleBulletMotorDeltaAngle(void)
{
    return ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
}

static float LoaderGetContinuousMotorSpeedDegPerSec(float shoot_rate)
{
    return shoot_rate * LoaderGetSingleBulletMotorDeltaAngle();
}
		
void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hfdcan3,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, // 20
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
							  .DeadBand = 30,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 1,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hfdcan3,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 50, // 10
                .Ki = 0.02,
                .Kd = 0,
				.DeadBand = 0,
				.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 150,
                .MaxOut = 35000,
            },
            .speed_PID = {
                .Kp = 4.5, // 10
                .Ki = 8, // 1
                .Kd = 0.02,
								.DeadBand = 1,//5
                .Improve = PID_OutputFilter | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5000,
                .MaxOut = 8000,
                .Output_LPF_RC = 0.03f,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 8000,
//						.angle_PID = {
//                .Kp = 25, // 8
//                .Ki = 0,
//                .Kd = 0.05,
//                .DeadBand = 0.1,
//                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                .IntegralLimit = 150,

//                .MaxOut = 500,
//            },
//            .speed_PID = {
//                .Kp = 100,  // 50
//                .Ki = 150, // 200
//                .Kd = 0,
//                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                .IntegralLimit = 5000,
//                .MaxOut = 10000,
//							  .DeadBand = 0,
//            },
							
							
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP, // 保持当前位置,所有拨盘模式统一走角度闭环
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 
    };
    loader = DJIMotorInit(&loader_config);
//    USART_PID_AutoTune_BindPrimaryPID(&loader->motor_controller.angle_PID);
//    USART_PID_AutoTune_BindSecondaryPID(&loader->motor_controller.speed_PID);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    uint32_t now_ms;
    float loader_dt_s;
    static float friction_l_current = 0;
    static float friction_r_current = 0;
    float target_speed = 0;

    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    now_ms = (uint32_t)DWT_GetTimeline_ms();

    if (loader_target_initialized == 0U)
    {
        loader_target_angle = loader->measure.total_angle;
        last_loader_ctrl_ms = now_ms;
        loader_target_initialized = 1U;
    }

    loader_dt_s = (float)(now_ms - last_loader_ctrl_ms) * 0.001f;
    if (loader_dt_s < 0.0f)
    {
        loader_dt_s = 0.0f;
    }
    else if (loader_dt_s > 0.05f)
    {
        // 防止任务卡顿后一次性积分过大的目标角
        loader_dt_s = 0.05f;
    }
    last_loader_ctrl_ms = now_ms;

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }


#if LOADER_AUTOSTEP_TEST_ENABLE
    DJIMotorOuterLoop(loader, ANGLE_LOOP);

    if (loader_autostep_initialized == 0U)
    {
        loader_target_angle = loader->measure.total_angle;
        next_loader_autostep_ms = now_ms + LOADER_AUTOSTEP_PERIOD_MS;
        loader_autostep_initialized = 1U;
    }
    else if ((int32_t)(now_ms - next_loader_autostep_ms) >= 0)
    {
        loader_target_angle += LOADER_AUTOSTEP_BULLET_COUNT * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
        next_loader_autostep_ms += LOADER_AUTOSTEP_PERIOD_MS;
    }

    DJIMotorSetRef(loader, loader_target_angle);
#else
    DJIMotorOuterLoop(loader, ANGLE_LOOP);

    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        if (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE)
        {
            // 连发/反转松手时立即锁定当前位置；单发/三发则保留上次目标直到执行完成。
            loader_target_angle = loader->measure.total_angle;
        }
        break;

    // 单发模式
    case LOAD_1_BULLET:
        if (last_load_mode != LOAD_1_BULLET) 
        {
            if (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE)
            {
                loader_target_angle = loader->measure.total_angle;
            }
            loader_target_angle += LoaderGetSingleBulletMotorDeltaAngle();
            hibernate_time = DWT_GetTimeline_ms(); 
            dead_time = 150;                       
        }                                                                          
        break;

    // 三连发模式
    case LOAD_3_BULLET:
        if (last_load_mode != LOAD_3_BULLET) 
        {
            if (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE)
            {
                loader_target_angle = loader->measure.total_angle;
            }
            loader_target_angle += 3.0f * LoaderGetSingleBulletMotorDeltaAngle();
            hibernate_time = DWT_GetTimeline_ms(); 
            dead_time = 300; 
        }
        break;

    // 连发模式: 按射频连续累加目标角,仍由角度环执行
    case LOAD_BURSTFIRE:
        if (last_load_mode != LOAD_BURSTFIRE && last_load_mode != LOAD_REVERSE)
        {
            loader_target_angle = loader->measure.total_angle;
        }
        loader_target_angle += LoaderGetContinuousMotorSpeedDegPerSec(shoot_cmd_recv.shoot_rate) * loader_dt_s;
        break;

    // 拨盘反转(退弹): 角度目标按相反方向连续积分
    case LOAD_REVERSE:
        if (last_load_mode != LOAD_REVERSE && last_load_mode != LOAD_BURSTFIRE)
        {
            loader_target_angle = loader->measure.total_angle;
        }
        loader_target_angle -= LoaderGetContinuousMotorSpeedDegPerSec(shoot_cmd_recv.shoot_rate) * loader_dt_s;
        break;

    default:
        while (1); // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    DJIMotorSetRef(loader, loader_target_angle);
#endif
				
    

// ==========================================================
    // 摩擦轮斜坡控制逻辑开始
    // ==========================================================
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        target_speed = FRICTION_FIXED_TARGET_SPEED;
    }
    else
    {
        target_speed = 0;
    }

    {
        friction_l_current = f_Ramp_Calc(friction_l_current, target_speed, FRICTION_RAMP_STEP);
        friction_r_current = f_Ramp_Calc(friction_r_current, target_speed, FRICTION_RAMP_STEP);
    }

    // 3. 将平滑后的当前速度下发给底层 PID
    DJIMotorSetRef(friction_l, friction_l_current);
    DJIMotorSetRef(friction_r, friction_r_current);

    // ==========================================================
    // 摩擦轮斜坡控制逻辑结束
    // ==========================================================

		last_load_mode = shoot_cmd_recv.load_mode;	
    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    shoot_feedback_data.friction_current = (int16_t)((abs((int)friction_l->measure.real_current) +
                                                      abs((int)friction_r->measure.real_current)) / 2);
    shoot_feedback_data.loader_current = (int16_t)abs((int)loader->measure.real_current);

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
//		USART_Vofa_Justfloat_Transmit(friction_l->measure.speed_aps,friction_l->motor_controller.pid_ref,(float)((int16_t)(friction_l->motor_can_instance->rx_buff[2] << 8 | friction_l->motor_can_instance->rx_buff[3]))*RPM_2_ANGLE_PER_SEC);		

    if ((now_ms - last_loader_pid_upload_ms) >= 50U)
    {
        last_loader_pid_upload_ms = now_ms;
        USART_PID_AutoTune_Transmit(now_ms,
                                    loader->motor_controller.angle_PID.Ref,
                                    loader->motor_controller.angle_PID.Measure,
                                    loader->motor_controller.angle_PID.Output,
                                    loader->motor_controller.angle_PID.Err,
                                    loader->motor_controller.angle_PID.Kp,
                                    loader->motor_controller.angle_PID.Ki,
                                    loader->motor_controller.angle_PID.Kd,
                                    loader->motor_controller.speed_PID.Kp,
                                    loader->motor_controller.speed_PID.Ki,
                                    loader->motor_controller.speed_PID.Kd);
    }

}
