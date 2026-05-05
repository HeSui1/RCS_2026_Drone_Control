#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "bsp_uart.h"

#include "ramp.h"

#define LOADER_AUTOSTEP_TEST_ENABLE 0
#define LOADER_AUTOSTEP_PERIOD_MS 1500U
#define LOADER_AUTOSTEP_BULLET_COUNT 1.0f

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
    friction_config.can_init_config.tx_id = 2,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 1; // 右摩擦轮,改txid和方向就行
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
                .Kp = 90, // 10
                .Ki = 0.5,
                .Kd = 0.5,
								.DeadBand = 2,
							  .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 150,
                .MaxOut = 5000,
            },
            .speed_PID = {
                .Kp = 60, // 10//60
                .Ki = 30, // 1//100
                .Kd = 0,
								.DeadBand = 1,//5
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5000,
                .MaxOut = 8000,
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
            .outer_loop_type = ANGLE_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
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

    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    now_ms = (uint32_t)DWT_GetTimeline_ms();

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
//    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
//    switch (shoot_cmd_recv.load_mode)
//    {
//    // 停止拨盘
//    case LOAD_STOP:
//        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
//        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
//        break;
//    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
//    case LOAD_1_BULLET:			// 激活能量机关/干扰对方用
//				DJIMotorOuterLoop(loader, ANGLE_LOOP); 
//        if (last_load_mode != LOAD_1_BULLET) 
//        {
//            // 基于电机当前的实际角度，往前减一发子弹的角度
//            loader_target_angle = loader->measure.total_angle - ONE_BULLET_DELTA_ANGLE;
//            hibernate_time = DWT_GetTimeline_ms(); 
//            dead_time = 150;                       
//        }                                                                     
//        DJIMotorSetRef(loader, loader_target_angle);
//				break;
//    // 三连发,如果不需要后续可能删除
//    case LOAD_3_BULLET:
//        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到速度环
//        DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE); // 增加3发
//        hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
//        dead_time = 300;                                                                        // 完成3发弹丸发射的时间
//        break;
//    // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
//    case LOAD_BURSTFIRE:
//        DJIMotorOuterLoop(loader, SPEED_LOOP);
//        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
//        // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
//        break;
//    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
//    // 也有可能需要从switch-case中独立出来
//    case LOAD_REVERSE:
//        DJIMotorOuterLoop(loader, SPEED_LOOP);
//				DJIMotorSetRef(loader, -shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
//        // ...
//        break;
//    default:
//        while (1)
//            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;

// 单发模式
    case LOAD_1_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP); 
        if (last_load_mode != LOAD_1_BULLET) 
        {
            // 【重点修复】: 输出轴角度(45度) * 减速比(36) = 转子需要转动的角度
            float delta_angle = ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER; 
            loader_target_angle = loader->measure.total_angle + delta_angle; 
            hibernate_time = DWT_GetTimeline_ms(); 
            dead_time = 150;                       
        }                                                                          
        DJIMotorSetRef(loader, loader_target_angle);
        break;

    // 三连发模式
    case LOAD_3_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        if (last_load_mode != LOAD_3_BULLET) 
        {
            // 【重点修复】: 3颗子弹的角度 * 减速比
            float delta_angle = 3.0f * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            loader_target_angle = loader->measure.total_angle + delta_angle; 
            hibernate_time = DWT_GetTimeline_ms(); 
            dead_time = 300; 
        }
        DJIMotorSetRef(loader, loader_target_angle);
        break;

    // 连发模式
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
        break;

    // 拨盘反转 (退弹)
    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, -shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
        break;

    default:
        while (1); // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }
#endif
				
    

// ==========================================================
    // 摩擦轮斜坡控制逻辑开始
    // ==========================================================
    static float friction_l_current = 0; // 静态变量：保存左摩擦轮当前实际下发的转速
    static float friction_r_current = 0; // 静态变量：保存右摩擦轮当前实际下发的转速
    
    float target_speed = 0; // 临时变量：当前期望的目标速度

    // 1. 根据指令确定目标速度 target_speed
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            target_speed = 5000;
            break;
        case SMALL_AMU_18:
            target_speed = 6000;
            break;
        case SMALL_AMU_30:
            target_speed = 8000;
            break;
        default: 
            target_speed = 40000; // 默认值
            break;
        }
    }
    else 
    {
        target_speed = 0; // 关闭摩擦轮时，目标速度设为0
    }

    // 2. 调用 ramp 函数进行平滑过渡
    // 这里的 15.0f 是步长。假设从 7000 降到 0，每 5ms 降 15，大约需要 2.3 秒停稳。
    // 如果你觉得刹车太慢，可以把 15.0f 改成 20.0f 或 30.0f。
    friction_l_current = f_Ramp_Calc(friction_l_current, target_speed, 4.0f);
    friction_r_current = f_Ramp_Calc(friction_r_current, target_speed, 4.0f);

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
