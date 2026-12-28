/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       shoot.c/h
  * @brief      ???????.
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. ???
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "shoot.h"
#include "main.h"

#include "cmsis_os.h"

#include "bsp_laser.h"
#include "bsp_fric.h"
#include "arm_math.h"
#include "user_lib.h"
#include "referee.h"

#include "CAN_receive.h"
#include "gimbal_behaviour.h"
#include "detect_task.h"
#include "detect_task.h"
#include "pid.h"
#include "robot_comm.h"


#define shoot_laser_on()    laser_on()      //??????????
#define shoot_laser_off()   laser_off()     //?????????
//???????IO
#define BUTTEN_TRIG_PIN HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin)




/**
  * @brief          ?????????????????????????????????????????1??????1?????????????????????????3min?????????????
  * @param[in]      void
  * @retval         void
  */
static void shoot_set_mode(uint8_t vision_active, uint8_t vision_fire, uint8_t vision_fric_on);
/**
  * @brief          ??????????
  * @param[in]      void
  * @retval         void
  */
static void shoot_feedback_update(void);

/**
  * @brief          ??????????
  * @param[in]      void
  * @retval         void
  */
static void trigger_motor_turn_back(void);

/**
  * @brief          ????????????????????????????????
  * @param[in]      void
  * @retval         void
  */
static void shoot_bullet_control(void);
static void shoot_fric_pid_init(void);
static void shoot_fric_update(void);
static uint8_t shoot_fric_is_ready(void);
static fp32 shoot_fric_target_rpm(fp32 ramp_out);



shoot_control_t shoot_control;

static fp32 shoot_fric_target_rpm(fp32 ramp_out)
{
    const fp32 span = (fp32)(FRIC_DOWN - FRIC_OFF);
    fp32 rpm = (ramp_out - (fp32)FRIC_OFF) * (FRIC_MAX_RPM / span);
    if (rpm < 0.0f)
    {
        rpm = 0.0f;
    }
    if (rpm > FRIC_MAX_RPM)
    {
        rpm = FRIC_MAX_RPM;
    }
    return rpm;
}

static uint8_t shoot_fric_is_ready(void)
{
    const motor_measure_t *m1 = get_friction_motor_measure_point(0);
    const motor_measure_t *m2 = get_friction_motor_measure_point(1);
    fp32 s1;
    fp32 s2;

    if (toe_is_error(FRIC_MOTOR1_TOE) || toe_is_error(FRIC_MOTOR2_TOE))
    {
        return 0;
    }
    if (shoot_control.fric1_ramp.out < 1500.0f || shoot_control.fric2_ramp.out < 1500.0f)
    {
        return 0;
    }
    s1 = (fp32)m1->speed_rpm * FRIC_MOTOR1_DIR;
    s2 = (fp32)m2->speed_rpm * FRIC_MOTOR2_DIR;
    return (s1 >= FRIC_READY_RPM && s2 >= FRIC_READY_RPM) ? 1 : 0;
}

static void shoot_fric_pid_init(void)
{
    const static fp32 fric_speed_pid[3] = {FRIC_SPEED_PID_KP, FRIC_SPEED_PID_KI, FRIC_SPEED_PID_KD};
    PID_init(&shoot_control.fric_speed_pid[0], PID_POSITION, fric_speed_pid,
             FRIC_SPEED_PID_MAX_OUT, FRIC_SPEED_PID_MAX_IOUT);
    PID_init(&shoot_control.fric_speed_pid[1], PID_POSITION, fric_speed_pid,
             FRIC_SPEED_PID_MAX_OUT, FRIC_SPEED_PID_MAX_IOUT);
    shoot_control.fric_current[0] = 0;
    shoot_control.fric_current[1] = 0;
}

static void shoot_fric_update(void)
{
    fp32 target_rpm[2];
    fp32 fwd_rpm[2];
    uint8_t both_online;

    if (shoot_control.shoot_mode == SHOOT_STOP)
    {
        for (uint8_t i = 0; i < 2; i++)
        {
            PID_clear(&shoot_control.fric_speed_pid[i]);
            shoot_control.fric_current[i] = 0;
            shoot_control.fric_target_rpm[i] = 0.0f;
        }
        shoot_control.fric1_ramp.out = (fp32)FRIC_OFF;
        shoot_control.fric2_ramp.out = (fp32)FRIC_OFF;
        CAN_cmd_friction(0, 0);
        return;
    }

    target_rpm[0] = shoot_fric_target_rpm(shoot_control.fric1_ramp.out);
    target_rpm[1] = shoot_fric_target_rpm(shoot_control.fric2_ramp.out);
    shoot_control.fric_target_rpm[0] = target_rpm[0];
    shoot_control.fric_target_rpm[1] = target_rpm[1];

    both_online = (!toe_is_error(FRIC_MOTOR1_TOE) && !toe_is_error(FRIC_MOTOR2_TOE));
    fwd_rpm[0] = (fp32)get_friction_motor_measure_point(0)->speed_rpm * FRIC_MOTOR1_DIR;
    fwd_rpm[1] = (fp32)get_friction_motor_measure_point(1)->speed_rpm * FRIC_MOTOR2_DIR;

    for (uint8_t i = 0; i < 2; i++)
    {
        uint8_t toe = (i == 0) ? FRIC_MOTOR1_TOE : FRIC_MOTOR2_TOE;
        fp32 dir;
        fp32 set_rpm;
        fp32 set;
        fp32 fdb;
        fp32 out;

        if (toe_is_error(toe))
        {
            PID_clear(&shoot_control.fric_speed_pid[i]);
            shoot_control.fric_current[i] = 0;
            continue;
        }

        /* Disable the speed loop near zero to avoid low-speed limit cycles. */
        if (target_rpm[i] < FRIC_MIN_CONTROL_RPM)
        {
            PID_clear(&shoot_control.fric_speed_pid[i]);
            shoot_control.fric_current[i] = 0;
            continue;
        }

        dir = (i == 0) ? FRIC_MOTOR1_DIR : FRIC_MOTOR2_DIR;
        set_rpm = target_rpm[i];
        if (both_online)
        {
            set_rpm += FRIC_SYNC_KP * (fwd_rpm[1 - i] - fwd_rpm[i]);
            if (set_rpm < 0.0f)
            {
                set_rpm = 0.0f;
            }
            if (set_rpm > FRIC_MAX_RPM)
            {
                set_rpm = FRIC_MAX_RPM;
            }
        }
        shoot_control.fric_target_rpm[i] = set_rpm;
        set = set_rpm * FRIC_RPM_TO_RADPS;
        fdb = fwd_rpm[i] * FRIC_RPM_TO_RADPS;
        PID_calc(&shoot_control.fric_speed_pid[i], fdb, set);
        out = shoot_control.fric_speed_pid[i].out * dir;
        if (out > FRIC_SPEED_PID_MAX_OUT)
        {
            out = FRIC_SPEED_PID_MAX_OUT;
        }
        if (out < -FRIC_SPEED_PID_MAX_OUT)
        {
            out = -FRIC_SPEED_PID_MAX_OUT;
        }
        shoot_control.fric_current[i] = (int16_t)out;
    }

    CAN_cmd_friction(shoot_control.fric_current[0], shoot_control.fric_current[1]);
}



/**
  * @brief          ???????????????PID????????????????
  * @param[in]      void
  * @retval         ?????
  */
void shoot_init(void)
{

    static const fp32 Trigger_speed_pid[3] = {TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
    shoot_control.shoot_mode = SHOOT_STOP;
    shoot_control.current_block_time = 0;
    //????????
    shoot_control.shoot_rc = get_remote_control_point();
    //??????
    shoot_control.shoot_motor_measure = get_trigger_motor_measure_point();
    //?????PID
    PID_init(&shoot_control.trigger_motor_pid, PID_POSITION, Trigger_speed_pid, TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
    //????????
    shoot_feedback_update();
    ramp_init(&shoot_control.fric1_ramp, SHOOT_CONTROL_TIME * 0.001f, FRIC_DOWN, FRIC_OFF);
    ramp_init(&shoot_control.fric2_ramp, SHOOT_CONTROL_TIME * 0.001f, FRIC_DOWN, FRIC_OFF);
    shoot_control.fric_pwm1 = FRIC_OFF;
    shoot_control.fric_pwm2 = FRIC_OFF;
    shoot_control.ecd_count = 0;
    shoot_control.angle = shoot_control.shoot_motor_measure->ecd * MOTOR_ECD_TO_ANGLE;
    shoot_control.given_current = 0;
    shoot_control.move_flag = 0;
    shoot_control.set_angle = shoot_control.angle;
    shoot_control.speed = 0.0f;
    shoot_control.speed_set = 0.0f;
    shoot_control.key_time = 0;
    shoot_control.trigger_motor_was_offline = 0;
    shoot_control.fric_need_restart = 0;
    shoot_fric_pid_init();
    shoot_control.fric_was_offline = 0;
    shoot_control.fric_target_rpm[0] = 0.0f;
    shoot_control.fric_target_rpm[1] = 0.0f;
}


/**
  * @brief          ??????
  * @param[in]      void
  * @retval         ????can?????
  */
int16_t shoot_control_loop(void)
{
    robot_shoot_cmd_t vision_cmd = {0};
    uint8_t vision_valid;
    uint8_t vision_active;
    uint8_t vision_fire;
    uint8_t vision_fric_on;

    vision_valid = robot_comm_get_shoot_cmd(&vision_cmd);
    /* 遥控器在线时继续走原有遥控逻辑；遥控器离线时才允许视觉接管发射。
     * 注意：DBUS 离线期间 gimbal_behaviour 会保持在 GIMBAL_ZERO_FORCE，
     * 必须使用 *_allow_jetson 变体，否则视觉发射永远被误拦停。 */
    vision_active = (uint8_t)(
        vision_valid && toe_is_error(DBUS_TOE) &&
        !gimbal_cmd_to_shoot_stop_allow_jetson());
    vision_fire = (uint8_t)(vision_active && vision_cmd.fire && vision_cmd.fric_on);
    vision_fric_on = (uint8_t)(vision_active && vision_cmd.fric_on);

    shoot_set_mode(vision_active, vision_fire, vision_fric_on);        //????????
    shoot_feedback_update(); //????????

    // ========== 检测发射机构断电重启 ==========
    // 通过拨弹轮CAN在线状态判断发射机构是否重新上电
    uint8_t trigger_is_offline = toe_is_error(TRIGGER_MOTOR_TOE);
    if (shoot_control.trigger_motor_was_offline && !trigger_is_offline)
    {
        // 拨弹轮从离线变为在线，说明发射机构重新上电了
        // 需要：1.重置摩擦轮 ramp，让摩擦轮重新启动
        //      2.强制停止发射，等待右拨杆重新操作
        shoot_control.fric_need_restart = 1;
        shoot_control.shoot_mode = SHOOT_STOP;
        shoot_control.current_block_time = 0;
    }
    shoot_control.trigger_motor_was_offline = trigger_is_offline;

    {
        uint8_t fric_is_offline = (toe_is_error(FRIC_MOTOR1_TOE) || toe_is_error(FRIC_MOTOR2_TOE));
        if (fric_is_offline)
        {
            shoot_control.shoot_mode = SHOOT_STOP;
            shoot_control.current_block_time = 0;
            if (!shoot_control.fric_was_offline)
            {
                shoot_control.fric_need_restart = 1;
                shoot_fric_pid_init();
            }
        }
        else if (shoot_control.fric_was_offline)
        {
            shoot_control.shoot_mode = SHOOT_STOP;
            shoot_control.current_block_time = 0;
            shoot_control.fric_need_restart = 1;
            shoot_fric_pid_init();
        }
        shoot_control.fric_was_offline = fric_is_offline;
    }

    // 如果需要重启摩擦轮，重置 ramp 到初始状态
    if (shoot_control.fric_need_restart)
    {
        ramp_init(&shoot_control.fric1_ramp, SHOOT_CONTROL_TIME * 0.001f, FRIC_DOWN, FRIC_OFF);
        ramp_init(&shoot_control.fric2_ramp, SHOOT_CONTROL_TIME * 0.001f, FRIC_DOWN, FRIC_OFF);
        shoot_control.fric_need_restart = 0;
    }


    if (shoot_control.shoot_mode == SHOOT_STOP)
    {
        //??????????????
        shoot_control.speed_set = 0.0f;
    }
    else if (shoot_control.shoot_mode == SHOOT_READY_FRIC)
    {
        //??????????????
        shoot_control.speed_set = 0.0f;
    }
    else if(shoot_control.shoot_mode ==SHOOT_READY_BULLET)
    {
        shoot_control.trigger_speed_set = 0.0f;
        shoot_control.speed_set = 0.0f;
        shoot_control.trigger_motor_pid.max_out = TRIGGER_READY_PID_MAX_OUT;
        shoot_control.trigger_motor_pid.max_iout = TRIGGER_READY_PID_MAX_IOUT;
    }
    else if (shoot_control.shoot_mode == SHOOT_READY)
    {
        //??????????????
         shoot_control.speed_set = 0.0f;
    }
    else if (shoot_control.shoot_mode == SHOOT_BULLET)
    {
        shoot_control.trigger_motor_pid.max_out = TRIGGER_BULLET_PID_MAX_OUT;
        shoot_control.trigger_motor_pid.max_iout = TRIGGER_BULLET_PID_MAX_IOUT;
        shoot_bullet_control();
    }
    else if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
    {
        trigger_motor_turn_back();
    }
    else if(shoot_control.shoot_mode == SHOOT_DONE)
    {
        shoot_control.speed_set = 0.0f;
    }

    if(shoot_control.shoot_mode == SHOOT_STOP)
    {
        shoot_laser_off();
        shoot_control.given_current = 0;
        //?????????????????????????????????????????????????
        ramp_calc(&shoot_control.fric1_ramp, -SHOOT_FRIC_PWM_ADD_VALUE);
        ramp_calc(&shoot_control.fric2_ramp, -SHOOT_FRIC_PWM_ADD_VALUE);
    }
    else
    {
        shoot_laser_on(); //??????
        //??????????PID
        PID_calc(&shoot_control.trigger_motor_pid, shoot_control.speed, shoot_control.speed_set);
        shoot_control.given_current = (int16_t)(shoot_control.trigger_motor_pid.out);
        /* 硬限流：任何模式下都不允许超过 3.5 A（±3500 码） */
        if (shoot_control.given_current > (int16_t)TRIGGER_CURRENT_LIMIT)
            shoot_control.given_current = (int16_t)TRIGGER_CURRENT_LIMIT;
        else if (shoot_control.given_current < -(int16_t)TRIGGER_CURRENT_LIMIT)
            shoot_control.given_current = -(int16_t)TRIGGER_CURRENT_LIMIT;
        if(shoot_control.shoot_mode < SHOOT_READY_BULLET)
        {
            shoot_control.given_current = 0;
        }
        //?????????????????????????????????????????????????
        ramp_calc(&shoot_control.fric1_ramp, SHOOT_FRIC_PWM_ADD_VALUE);
        ramp_calc(&shoot_control.fric2_ramp, SHOOT_FRIC_PWM_ADD_VALUE);

    }

    shoot_control.fric_pwm1 = (uint16_t)(shoot_control.fric1_ramp.out);
    shoot_control.fric_pwm2 = (uint16_t)(shoot_control.fric2_ramp.out);
    shoot_fric_update();
    return shoot_control.given_current;
}

/**
  * @brief          ???????????
  *                 ?????????
  *                 - ????????????????????
  *                 - ?????????????????????????
  *                 - ?????????
  *                 ??????????????????????
  *                 - Q???????????
  *                 - E??????????
  *                 - ????????????????
  *                 - ????????????????
  * @param[in]      void
  * @retval         void
  */
static void shoot_set_mode(uint8_t vision_active, uint8_t vision_fire, uint8_t vision_fric_on)
{
    static uint8_t keyboard_control_fric = 0;  //键盘控制摩擦轮标志

    //获取遥控器拨杆状态
    int8_t rc_s = shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL];
    int8_t rc_s_left = shoot_control.shoot_rc->rc.s[0];   //左拨杆

    if (vision_active)
    {
        keyboard_control_fric = 0;

        if (!vision_fric_on)
        {
            shoot_control.shoot_mode = SHOOT_STOP;
            shoot_control.current_block_time = 0;
        }
        else
        {
            if (shoot_control.shoot_mode == SHOOT_STOP)
            {
                shoot_control.shoot_mode = SHOOT_READY_FRIC;
            }
        }
    }
    else
    {
        //=================== Q/E键控制摩擦轮 ===================
        //Q键开启摩擦轮
        if (shoot_control.shoot_rc->key.v & SHOOT_ON_KEYBOARD)
        {
            keyboard_control_fric = 1;
            shoot_control.shoot_mode = SHOOT_READY_FRIC;
        }
        //E键关闭摩擦轮
        else if (shoot_control.shoot_rc->key.v & SHOOT_OFF_KEYBOARD)
        {
            keyboard_control_fric = 1;
            shoot_control.shoot_mode = SHOOT_STOP;
            shoot_control.current_block_time = 0;
        }

        //如果左拨杆不在下位，重置键盘控制标志
        if (keyboard_control_fric && !switch_is_down(rc_s_left))
        {
            keyboard_control_fric = 0;
        }

        //=================== 遥控器模式控制（键盘控制未激活时） ===================
        if (keyboard_control_fric == 0)
        {
            //右拨杆下 = 停止
            if (switch_is_down(rc_s))
            {
                shoot_control.shoot_mode = SHOOT_STOP;
                shoot_control.current_block_time = 0;
            }
            //右拨杆中/上 = 摩擦轮启动
            else if (switch_is_mid(rc_s) || switch_is_up(rc_s))
            {
                shoot_control.shoot_mode = SHOOT_READY_FRIC;
            }
        }
    }

    //=================== 摩擦轮启动后自动进入拨弹轮准备状态 ===================
    if (shoot_control.shoot_mode == SHOOT_READY_FRIC && shoot_fric_is_ready())
    {
        shoot_control.shoot_mode = SHOOT_READY_BULLET;
    }

    //=================== 拨弹轮控制 ===================
    if (shoot_control.shoot_mode >= SHOOT_READY_BULLET)
    {
        uint8_t fric_ready = shoot_fric_is_ready();

        if (vision_active)
        {
            if (fric_ready && vision_fire && vision_fric_on)
            {
                shoot_control.shoot_mode = SHOOT_CONTINUE_BULLET;
                shoot_control.trigger_speed_set = CONTINUE_TRIGGER_SPEED;
            }
            else if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
            {
                shoot_control.shoot_mode = SHOOT_READY_BULLET;
                shoot_control.block_time = 0;
                shoot_control.reverse_time = 0;
                shoot_control.current_block_time = 0;
                shoot_control.trigger_speed_set = CONTINUE_TRIGGER_SPEED;
            }
        }
        else
        {
            // 鼠标右键按下且摩擦轮就绪，拨弹轮反转
            if (fric_ready && shoot_control.press_r)
            {
                shoot_control.shoot_mode = SHOOT_CONTINUE_BULLET;
                shoot_control.trigger_speed_set = -4.0f;  // 反转速度
            }
            // 鼠标左键按下 或 右拨杆上拨，且摩擦轮就绪，拨弹轮转动（连发模式）
            else if (fric_ready && (shoot_control.press_l || switch_is_up(rc_s)))
            {
                shoot_control.shoot_mode = SHOOT_CONTINUE_BULLET;
                shoot_control.trigger_speed_set = CONTINUE_TRIGGER_SPEED;  // 正转速度
            }
            // 停止拨弹
            else if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
            {
                shoot_control.shoot_mode = SHOOT_READY_BULLET;
                shoot_control.block_time = 0;
                shoot_control.reverse_time = 0;
                shoot_control.current_block_time = 0;
                shoot_control.trigger_speed_set = CONTINUE_TRIGGER_SPEED;  // 重置为正数
            }
        }
    }

    //=================== 热量限制 ===================
    get_shoot_heat0_limit_and_heat0(&shoot_control.heat_limit, &shoot_control.heat);
    if (!toe_is_error(REFEREE_TOE) &&
        (shoot_control.heat + SHOOT_HEAT_REMAIN_VALUE > shoot_control.heat_limit))
    {
        if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
        {
            shoot_control.shoot_mode = SHOOT_READY_BULLET;
        }
    }

    //=================== 安全停止 ===================
    if (vision_active ? gimbal_cmd_to_shoot_stop_allow_jetson() : gimbal_cmd_to_shoot_stop())
    {
        shoot_control.shoot_mode = SHOOT_STOP;
        shoot_control.current_block_time = 0;
        keyboard_control_fric = 0;
    }

    // 遥控器离线且没有有效视觉发射指令：强制停止，避免旧开关状态误触发。
    if (!vision_active && toe_is_error(DBUS_TOE))
    {
        shoot_control.shoot_mode = SHOOT_STOP;
        shoot_control.current_block_time = 0;
        keyboard_control_fric = 0;
    }
}

/**
  * @brief          ??????????
  * @param[in]      void
  * @retval         void
  */
static void shoot_feedback_update(void)
{

    static fp32 speed_fliter_1 = 0.0f;
    static fp32 speed_fliter_2 = 0.0f;
    static fp32 speed_fliter_3 = 0.0f;

    //?????????????????
    static const fp32 fliter_num[3] = {1.725709860247969f, -0.75594777109163436f, 0.030237910843665373f};

    //?????????
    speed_fliter_1 = speed_fliter_2;
    speed_fliter_2 = speed_fliter_3;
    speed_fliter_3 = speed_fliter_2 * fliter_num[0] + speed_fliter_1 * fliter_num[1] + (shoot_control.shoot_motor_measure->speed_rpm * MOTOR_RPM_TO_SPEED) * fliter_num[2];
    shoot_control.speed = speed_fliter_3;

    //??????????? ??????????????? ???????? 36???????????????????????????????????????????
    if (shoot_control.shoot_motor_measure->ecd - shoot_control.shoot_motor_measure->last_ecd > HALF_ECD_RANGE)
    {
        shoot_control.ecd_count--;
    }
    else if (shoot_control.shoot_motor_measure->ecd - shoot_control.shoot_motor_measure->last_ecd < -HALF_ECD_RANGE)
    {
        shoot_control.ecd_count++;
    }

    if (shoot_control.ecd_count == FULL_COUNT)
    {
        shoot_control.ecd_count = -(FULL_COUNT - 1);
    }
    else if (shoot_control.ecd_count == -FULL_COUNT)
    {
        shoot_control.ecd_count = FULL_COUNT - 1;
    }

    //???????????
    shoot_control.angle = (shoot_control.ecd_count * ECD_RANGE + shoot_control.shoot_motor_measure->ecd) * MOTOR_ECD_TO_ANGLE;
    //???????
    shoot_control.key = BUTTEN_TRIG_PIN;
    //?????
    shoot_control.last_press_l = shoot_control.press_l;
    shoot_control.last_press_r = shoot_control.press_r;
    shoot_control.press_l = shoot_control.shoot_rc->mouse.press_l;
    shoot_control.press_r = shoot_control.shoot_rc->mouse.press_r;
    //???????
    if (shoot_control.press_l)
    {
        if (shoot_control.press_l_time < PRESS_LONG_TIME)
        {
            shoot_control.press_l_time++;
        }
    }
    else
    {
        shoot_control.press_l_time = 0;
    }

    if (shoot_control.press_r)
    {
        if (shoot_control.press_r_time < PRESS_LONG_TIME)
        {
            shoot_control.press_r_time++;
        }
    }
    else
    {
        shoot_control.press_r_time = 0;
    }

    //???????????????
    if (shoot_control.shoot_mode != SHOOT_STOP && switch_is_down(shoot_control.shoot_rc->rc.s[SHOOT_RC_MODE_CHANNEL]))
    {

        if (shoot_control.rc_s_time < RC_S_LONG_TIME)
        {
            shoot_control.rc_s_time++;
        }
    }
    else
    {
        shoot_control.rc_s_time = 0;
    }

}

static void trigger_motor_turn_back(void)
{
    // 如果是手动设置的反转速度（负值），直接使用，不应用卡弹检测逻辑
    if (shoot_control.trigger_speed_set < 0)
    {
        shoot_control.speed_set = shoot_control.trigger_speed_set;
        return;
    }

    // 电流堵转判据：电流持续超过阈值 且 转速仍然很低 -> 判定堵弹，直接进入反转
    if (shoot_control.speed < BLOCK_TRIGGER_SPEED &&
        shoot_control.shoot_motor_measure->given_current > TRIGGER_BLOCK_CURRENT)
    {
        if (shoot_control.current_block_time < TRIGGER_BLOCK_CURRENT_TIME)
            shoot_control.current_block_time++;
    }
    else
    {
        shoot_control.current_block_time = 0;
    }
    if (shoot_control.current_block_time >= TRIGGER_BLOCK_CURRENT_TIME)
    {
        shoot_control.block_time = BLOCK_TIME;   // 直接进入反转
        shoot_control.current_block_time = 0;
    }

    if( shoot_control.block_time < BLOCK_TIME)
    {
        shoot_control.speed_set = shoot_control.trigger_speed_set;
    }
    else
    {
        fp32 rev_spd = (shoot_control.trigger_speed_set > 10.0f) ? 10.0f : shoot_control.trigger_speed_set;
        shoot_control.speed_set = -rev_spd;
    }

    if(fabs(shoot_control.speed) < BLOCK_TRIGGER_SPEED && shoot_control.block_time < BLOCK_TIME)
    {
        shoot_control.block_time++;
        shoot_control.reverse_time = 0;
    }
    else if (shoot_control.block_time == BLOCK_TIME && shoot_control.reverse_time < REVERSE_TIME)
    {
        shoot_control.reverse_time++;
    }
    else
    {
        shoot_control.block_time = 0;
    }
}

/**
  * @brief          ????????????????????????????????
  * @param[in]      void
  * @retval         void
  */
static void shoot_bullet_control(void)
{

    //??????? 1/4PI????
    if (shoot_control.move_flag == 0)
    {
        shoot_control.set_angle = rad_format(shoot_control.angle + PI_TEN);
        shoot_control.move_flag = 1;
    }
    if(shoot_control.key == SWITCH_TRIGGER_OFF)
    {

        shoot_control.shoot_mode = SHOOT_DONE;
    }
    //??????????
    if (rad_format(shoot_control.set_angle - shoot_control.angle) > 0.05f)
    {
        //?????????????????
        shoot_control.trigger_speed_set = TRIGGER_SPEED;
        trigger_motor_turn_back();
    }
    else
    {
        shoot_control.move_flag = 0;
    }
}

