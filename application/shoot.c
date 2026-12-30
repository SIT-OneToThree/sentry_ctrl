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
static void shoot_fric_pid_init(void);
static void shoot_fric_reset_state(void);
static void shoot_fric_update(void);
static uint8_t shoot_fric_is_ready(void);
static uint8_t shoot_motor_is_offline(uint8_t toe);
static void shoot_trigger_reset_state(void);
static int16_t shoot_trigger_update(void);
static fp32 shoot_pi_step(fp32 err, fp32 kp, fp32 ki, fp32 dt, fp32 ff, fp32 max_out, fp32 *iout);



shoot_control_t shoot_control;

const shoot_control_t *get_shoot_control_point(void)
{
    return &shoot_control;
}

static fp32 shoot_pi_step(fp32 err, fp32 kp, fp32 ki, fp32 dt, fp32 ff, fp32 max_out, fp32 *iout)
{
    fp32 p_out = kp * err;
    fp32 i_next = fp32_constrain((*iout) + ki * dt * err, -max_out, max_out);
    fp32 raw_out = p_out + i_next + ff;
    /* Clamping anti-windup: freeze integral when saturated and error pushes deeper into saturation. */
    if (!((raw_out >= max_out && err > 0.0f) || (raw_out <= -max_out && err < 0.0f)))
    {
        *iout = i_next;
    }
    return fp32_constrain(p_out + (*iout) + ff, -max_out, max_out);
}

static uint8_t shoot_motor_is_offline(uint8_t toe)
{
    const error_t *err_list = get_error_list_point();
    uint32_t now_tick = xTaskGetTickCount();
    int32_t elapsed;

    if (toe_is_error(toe))
    {
        return 1U;
    }
    elapsed = (int32_t)(now_tick - err_list[toe].new_time);
    if (elapsed > (int32_t)SHOOT_FEEDBACK_TIMEOUT_MS)
    {
        return 1U;
    }
    return 0U;
}

static uint8_t shoot_fric_is_ready(void)
{
    const motor_measure_t *m1 = get_friction_motor_measure_point(0);
    const motor_measure_t *m2 = get_friction_motor_measure_point(1);
    fp32 s1;
    fp32 s2;
    fp32 drop_limit;

    if (shoot_control.shoot_mode == SHOOT_STOP || shoot_control.fric_fault)
    {
        return 0U;
    }
    if (shoot_motor_is_offline(FRIC_MOTOR1_TOE) || shoot_motor_is_offline(FRIC_MOTOR2_TOE))
    {
        return 0U;
    }
    if (m1->temperate >= FRIC_OVER_TEMP_C || m2->temperate >= FRIC_OVER_TEMP_C)
    {
        return 0U;
    }
    if (fabsf((fp32)m1->speed_rpm) > FRIC_OVER_SPEED_RPM ||
        fabsf((fp32)m2->speed_rpm) > FRIC_OVER_SPEED_RPM)
    {
        return 0U;
    }
    s1 = (fp32)m1->speed_rpm * FRIC_MOTOR1_DIR;
    s2 = (fp32)m2->speed_rpm * FRIC_MOTOR2_DIR;
    drop_limit = FRIC_MAX_RPM * FRIC_DROP_REVOKE_RATIO;
    if (s1 < drop_limit || s2 < drop_limit)
    {
        return 0U;
    }
    return shoot_control.fric_ready;
}

static void shoot_fric_reset_state(void)
{
    for (uint8_t i = 0; i < 2; i++)
    {
        PID_clear(&shoot_control.fric_speed_pid[i]);
        shoot_control.fric_current[i] = 0;
        shoot_control.fric_target_rpm[i] = 0.0f;
        shoot_control.fric_iout[i] = 0.0f;
        shoot_control.fric_last_fwd_rpm[i] = 0.0f;
        shoot_control.fric_accel_filt[i] = 0.0f;
        shoot_control.fric_boost_ms[i] = 0U;
        shoot_control.fric_boost_latched[i] = 0U;
    }
    shoot_control.fric_ramp_rpm = 0.0f;
    shoot_control.fric_ready_ms = 0U;
    shoot_control.fric_ready = 0U;
    shoot_control.fric_fault = 0U;
    shoot_control.fric1_ramp.out = (fp32)FRIC_OFF;
    shoot_control.fric2_ramp.out = (fp32)FRIC_OFF;
    shoot_control.fric_pwm1 = FRIC_OFF;
    shoot_control.fric_pwm2 = FRIC_OFF;
}

static void shoot_fric_pid_init(void)
{
    const static fp32 fric_speed_pid[3] = {FRIC_PI_KP, FRIC_PI_KI, 0.0f};
    PID_init(&shoot_control.fric_speed_pid[0], PID_POSITION, fric_speed_pid,
             FRIC_CMD_MAX, FRIC_CMD_MAX);
    PID_init(&shoot_control.fric_speed_pid[1], PID_POSITION, fric_speed_pid,
             FRIC_CMD_MAX, FRIC_CMD_MAX);
    shoot_fric_reset_state();
}

static void shoot_fric_update(void)
{
    const fp32 dt = (fp32)SHOOT_CONTROL_TIME * 0.001f;
    const fp32 accel_alpha = (fp32)SHOOT_CONTROL_TIME / (FRIC_ACCEL_TAU_MS + (fp32)SHOOT_CONTROL_TIME);
    const motor_measure_t *m[2];
    fp32 fwd_rpm[2];
    uint8_t offline[2];
    uint8_t any_fault = 0U;

    if (shoot_control.shoot_mode == SHOOT_STOP)
    {
        shoot_fric_reset_state();
        CAN_cmd_friction(0, 0);
        return;
    }

    m[0] = get_friction_motor_measure_point(0);
    m[1] = get_friction_motor_measure_point(1);
    offline[0] = shoot_motor_is_offline(FRIC_MOTOR1_TOE);
    offline[1] = shoot_motor_is_offline(FRIC_MOTOR2_TOE);
    fwd_rpm[0] = (fp32)m[0]->speed_rpm * FRIC_MOTOR1_DIR;
    fwd_rpm[1] = (fp32)m[1]->speed_rpm * FRIC_MOTOR2_DIR;

    for (uint8_t i = 0; i < 2; i++)
    {
        if (offline[i] ||
            m[i]->temperate >= FRIC_OVER_TEMP_C ||
            fabsf((fp32)m[i]->speed_rpm) > FRIC_OVER_SPEED_RPM)
        {
            any_fault = 1U;
        }
    }

    if (any_fault)
    {
        shoot_control.fric_fault = 1U;
        shoot_control.fric_ready = 0U;
        shoot_control.fric_ready_ms = 0U;
        for (uint8_t i = 0; i < 2; i++)
        {
            shoot_control.fric_iout[i] = 0.0f;
            shoot_control.fric_boost_ms[i] = 0U;
            shoot_control.fric_boost_latched[i] = 0U;
            shoot_control.fric_current[i] = 0;
        }
        CAN_cmd_friction(0, 0);
        return;
    }

    shoot_control.fric_fault = 0U;

    /* Two-stage startup ramp: soft FOC breakaway (0->800 rpm @ 4000 rpm/s) then 10000 rpm/s (~0.62s total) */
    {
        fp32 accel = (shoot_control.fric_ramp_rpm < FRIC_BREAKAWAY_RPM)
                         ? FRIC_BREAKAWAY_ACCEL_RPMS
                         : FRIC_RAMP_ACCEL_RPMS;
        shoot_control.fric_ramp_rpm += accel * dt;
    }
    if (shoot_control.fric_ramp_rpm > FRIC_MAX_RPM)
    {
        shoot_control.fric_ramp_rpm = FRIC_MAX_RPM;
    }
    shoot_control.fric_target_rpm[0] = shoot_control.fric_ramp_rpm;
    shoot_control.fric_target_rpm[1] = shoot_control.fric_ramp_rpm;

    /* Update readiness state: ramp complete & errors/diff <= 400 rpm for 35 ms; revoke below 50%. */
    {
        fp32 drop_limit = FRIC_MAX_RPM * FRIC_DROP_REVOKE_RATIO;
        if (shoot_control.fric_ready)
        {
            if (fwd_rpm[0] < drop_limit || fwd_rpm[1] < drop_limit)
            {
                shoot_control.fric_ready = 0U;
                shoot_control.fric_ready_ms = 0U;
            }
        }
        else
        {
            uint8_t in_band = (uint8_t)(
                (shoot_control.fric_ramp_rpm >= (FRIC_MAX_RPM - 1.0f)) &&
                (fabsf(FRIC_MAX_RPM - fwd_rpm[0]) <= FRIC_READY_ERR_RPM) &&
                (fabsf(FRIC_MAX_RPM - fwd_rpm[1]) <= FRIC_READY_ERR_RPM) &&
                (fabsf(fwd_rpm[0] - fwd_rpm[1]) <= FRIC_READY_ERR_RPM));
            if (in_band)
            {
                if (shoot_control.fric_ready_ms < FRIC_READY_HOLD_MS)
                {
                    shoot_control.fric_ready_ms++;
                }
                if (shoot_control.fric_ready_ms >= FRIC_READY_HOLD_MS)
                {
                    shoot_control.fric_ready = 1U;
                }
            }
            else
            {
                shoot_control.fric_ready_ms = 0U;
            }
        }
    }

    for (uint8_t i = 0; i < 2; i++)
    {
        fp32 dir = (i == 0) ? FRIC_MOTOR1_DIR : FRIC_MOTOR2_DIR;
        fp32 raw_accel = (fwd_rpm[i] - shoot_control.fric_last_fwd_rpm[i]) / dt;
        fp32 sync_ff = 0.0f;
        fp32 boost_ff = 0.0f;
        fp32 cmd_limit = (shoot_control.fric_ramp_rpm < FRIC_BREAKAWAY_RPM)
                             ? FRIC_BREAKAWAY_CMD_MAX
                             : FRIC_CMD_MAX;
        fp32 err;
        fp32 cmd_fwd;

        shoot_control.fric_accel_filt[i] += accel_alpha * (raw_accel - shoot_control.fric_accel_filt[i]);
        shoot_control.fric_last_fwd_rpm[i] = fwd_rpm[i];

        if (shoot_control.fric_ramp_rpm < FRIC_MIN_CONTROL_RPM)
        {
            shoot_control.fric_iout[i] = 0.0f;
            shoot_control.fric_current[i] = 0;
            continue;
        }

        /* Enable sync feedforward only after both wheels break away above 500 rpm */
        if (fwd_rpm[0] >= 500.0f && fwd_rpm[1] >= 500.0f)
        {
            sync_ff = fp32_constrain(FRIC_SYNC_FF_KP * (fwd_rpm[1 - i] - fwd_rpm[i]),
                                     -FRIC_SYNC_FF_MAX, FRIC_SYNC_FF_MAX);
        }

        /* Shot-entry speed-drop feedforward boost: only when actual rpm dropped below target - 30 rpm
         * so overspeed deceleration never self-triggers a positive boost limit cycle! */
        if (shoot_control.fric_ramp_rpm >= (FRIC_MAX_RPM * 0.8f) &&
            fwd_rpm[i] < (shoot_control.fric_ramp_rpm - 30.0f) &&
            shoot_control.fric_accel_filt[i] < -FRIC_DROP_ACCEL_THRESH)
        {
            if (!shoot_control.fric_boost_latched[i])
            {
                boost_ff = fp32_constrain((-shoot_control.fric_accel_filt[i]) * FRIC_BOOST_GAIN,
                                          0.0f, FRIC_BOOST_MAX);
                shoot_control.fric_boost_ms[i]++;
                if (shoot_control.fric_boost_ms[i] >= FRIC_BOOST_MAX_MS)
                {
                    shoot_control.fric_boost_latched[i] = 1U;
                }
            }
        }
        else
        {
            shoot_control.fric_boost_ms[i] = 0U;
            shoot_control.fric_boost_latched[i] = 0U;
        }

        err = shoot_control.fric_ramp_rpm - fwd_rpm[i];
        cmd_fwd = shoot_pi_step(err, FRIC_PI_KP, FRIC_PI_KI, dt,
                                sync_ff + boost_ff, cmd_limit, &shoot_control.fric_iout[i]);
        shoot_control.fric_current[i] = (int16_t)(cmd_fwd * dir);
    }

    shoot_control.fric_pwm1 = (uint16_t)(FRIC_OFF + (shoot_control.fric_ramp_rpm / FRIC_MAX_RPM) * (FRIC_DOWN - FRIC_OFF));
    shoot_control.fric_pwm2 = shoot_control.fric_pwm1;
    CAN_cmd_friction(shoot_control.fric_current[0], shoot_control.fric_current[1]);
}

static void shoot_trigger_reset_state(void)
{
    shoot_control.trigger_target_rpm = 0.0f;
    shoot_control.trigger_ramp_rpm = 0.0f;
    shoot_control.trigger_iout = 0.0f;
    shoot_control.trigger_last_cmd = 0;
    shoot_control.trigger_jam_ms = 0U;
    shoot_control.trigger_unjam_ms = 0U;
    shoot_control.trigger_unjam_retry = 0U;
    shoot_control.trigger_jam_locked = 0U;
    shoot_control.trigger_brake_ms = 0U;
    shoot_control.trigger_was_firing = 0U;
    shoot_control.given_current = 0;
}

static int16_t shoot_trigger_update(void)
{
    const fp32 dt = (fp32)SHOOT_CONTROL_TIME * 0.001f;
    const fp32 rpm = (fp32)shoot_control.shoot_motor_measure->speed_rpm;
    fp32 cmd = 0.0f;

    if (shoot_control.shoot_mode < SHOOT_READY_BULLET ||
        shoot_motor_is_offline(TRIGGER_MOTOR_TOE))
    {
        shoot_trigger_reset_state();
        return 0;
    }

    if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
    {
        if (shoot_control.trigger_target_rpm < 0.0f)
        {
            /* Manual reverse (e.g. RMB): direct PI without jam detection or stop pullback */
            shoot_control.trigger_was_firing = 0U;
            shoot_control.trigger_brake_ms = 0U;
            shoot_control.trigger_unjam_ms = 0U;
            shoot_control.trigger_jam_ms = 0U;
            shoot_control.trigger_jam_locked = 0U;
            cmd = shoot_pi_step(shoot_control.trigger_target_rpm - rpm,
                                TRIGGER_PI_KP, TRIGGER_PI_KI, dt, 0.0f,
                                TRIGGER_CURRENT_LIMIT, &shoot_control.trigger_iout);
        }
        else if (shoot_control.trigger_jam_locked)
        {
            /* Exceeded 8 unjam retries: hold stiff zero-speed damping until fire is released */
            shoot_control.trigger_iout = 0.0f;
            cmd = (fabsf(rpm) <= TRIGGER_HOLD_DEADBAND_RPM)
                      ? 0.0f
                      : fp32_constrain(-TRIGGER_HOLD_DAMP_KP * rpm,
                                       -TRIGGER_CURRENT_LIMIT, TRIGGER_CURRENT_LIMIT);
        }
        else
        {
            if (!shoot_control.trigger_was_firing)
            {
                shoot_control.trigger_was_firing = 1U;
                shoot_control.trigger_brake_ms = 0U;
                shoot_control.trigger_iout = 0.0f;
                shoot_control.trigger_ramp_rpm = (rpm > 0.0f) ? rpm : 0.0f;
                if (shoot_control.trigger_ramp_rpm > shoot_control.trigger_target_rpm)
                {
                    shoot_control.trigger_ramp_rpm = shoot_control.trigger_target_rpm;
                }
            }

            if (shoot_control.trigger_unjam_ms > 0U)
            {
                /* Unjam reverse at -3600 rpm for 220 ms */
                shoot_control.trigger_unjam_ms--;
                cmd = shoot_pi_step(TRIGGER_UNJAM_RPM - rpm,
                                    TRIGGER_PI_KP, TRIGGER_PI_KI, dt, 0.0f,
                                    TRIGGER_CURRENT_LIMIT, &shoot_control.trigger_iout);
                if (shoot_control.trigger_unjam_ms == 0U)
                {
                    shoot_control.trigger_iout = 0.0f;
                    shoot_control.trigger_ramp_rpm = 0.0f;
                }
            }
            else
            {
                /* Normal forward feeding: 60000 rpm/s ramp (0 -> 3600 rpm in 60 ms) */
                shoot_control.trigger_ramp_rpm += TRIGGER_RAMP_ACCEL_RPMS * dt;
                if (shoot_control.trigger_ramp_rpm > shoot_control.trigger_target_rpm)
                {
                    shoot_control.trigger_ramp_rpm = shoot_control.trigger_target_rpm;
                }

                if (rpm >= TRIGGER_UNJAM_RECOVER_RPM)
                {
                    shoot_control.trigger_unjam_retry = 0U;
                    shoot_control.trigger_jam_ms = 0U;
                }
                else if (fabsf(rpm) < TRIGGER_JAM_RPM &&
                         fabsf((fp32)shoot_control.trigger_last_cmd) >= TRIGGER_JAM_CMD)
                {
                    if (shoot_control.trigger_jam_ms < TRIGGER_JAM_TIME_MS)
                    {
                        shoot_control.trigger_jam_ms++;
                    }
                    if (shoot_control.trigger_jam_ms >= TRIGGER_JAM_TIME_MS)
                    {
                        shoot_control.trigger_jam_ms = 0U;
                        shoot_control.trigger_iout = 0.0f;
                        if (shoot_control.trigger_unjam_retry < TRIGGER_UNJAM_MAX_RETRY)
                        {
                            shoot_control.trigger_unjam_retry++;
                            shoot_control.trigger_unjam_ms = TRIGGER_UNJAM_TIME_MS;
                        }
                        else
                        {
                            shoot_control.trigger_jam_locked = 1U;
                        }
                    }
                }
                else
                {
                    shoot_control.trigger_jam_ms = 0U;
                }

                if (shoot_control.trigger_unjam_ms > 0U)
                {
                    cmd = shoot_pi_step(TRIGGER_UNJAM_RPM - rpm,
                                        TRIGGER_PI_KP, TRIGGER_PI_KI, dt, 0.0f,
                                        TRIGGER_CURRENT_LIMIT, &shoot_control.trigger_iout);
                }
                else if (shoot_control.trigger_jam_locked)
                {
                    cmd = (fabsf(rpm) <= TRIGGER_HOLD_DEADBAND_RPM)
                              ? 0.0f
                              : fp32_constrain(-TRIGGER_HOLD_DAMP_KP * rpm,
                                               -TRIGGER_CURRENT_LIMIT, TRIGGER_CURRENT_LIMIT);
                }
                else
                {
                    cmd = shoot_pi_step(shoot_control.trigger_ramp_rpm - rpm,
                                        TRIGGER_PI_KP, TRIGGER_PI_KI, dt, 0.0f,
                                        TRIGGER_CURRENT_LIMIT, &shoot_control.trigger_iout);
                }
            }
        }
    }
    else
    {
        /* Stop-firing transition: trigger 35 ms active brake + ~35 deg pullback to relieve feed tension */
        if (shoot_control.trigger_was_firing)
        {
            shoot_control.trigger_was_firing = 0U;
            shoot_control.trigger_brake_ms = TRIGGER_BRAKE_TIME_MS;
            shoot_control.trigger_iout = 0.0f;
            shoot_control.trigger_ramp_rpm = 0.0f;
            shoot_control.trigger_jam_ms = 0U;
            shoot_control.trigger_unjam_ms = 0U;
            shoot_control.trigger_jam_locked = 0U;
        }

        if (shoot_control.trigger_brake_ms > 0U)
        {
            shoot_control.trigger_brake_ms--;
            cmd = fp32_constrain(TRIGGER_BRAKE_KP * (TRIGGER_BRAKE_RPM - rpm),
                                 -TRIGGER_CURRENT_LIMIT, TRIGGER_CURRENT_LIMIT);
        }
        else if (fabsf(rpm) <= TRIGGER_HOLD_DEADBAND_RPM)
        {
            cmd = 0.0f;
        }
        else
        {
            cmd = fp32_constrain(-TRIGGER_HOLD_DAMP_KP * rpm,
                                 -TRIGGER_CURRENT_LIMIT, TRIGGER_CURRENT_LIMIT);
        }
    }

    /* Overspeed protection (> 5500 rpm rotor): force stiff zero-speed damping */
    if (fabsf(rpm) > TRIGGER_OVER_SPEED_RPM)
    {
        shoot_control.trigger_iout = 0.0f;
        cmd = fp32_constrain(-TRIGGER_HOLD_DAMP_KP * rpm,
                             -TRIGGER_CURRENT_LIMIT, TRIGGER_CURRENT_LIMIT);
    }

    shoot_control.trigger_last_cmd = (int16_t)cmd;
    shoot_control.given_current = (int16_t)cmd;
    return shoot_control.given_current;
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
    shoot_trigger_reset_state();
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

    // 如果需要重启摩擦轮，重置状态到初始停机
    if (shoot_control.fric_need_restart)
    {
        shoot_fric_reset_state();
        shoot_trigger_reset_state();
        shoot_control.fric_need_restart = 0;
    }

    if (shoot_control.shoot_mode == SHOOT_STOP)
    {
        shoot_laser_off();
    }
    else
    {
        shoot_laser_on();
    }

    shoot_fric_update();
    return shoot_trigger_update();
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
                shoot_control.trigger_target_rpm = TRIGGER_TARGET_RPM;
            }
            else if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
            {
                shoot_control.shoot_mode = SHOOT_READY_BULLET;
                shoot_control.trigger_target_rpm = 0.0f;
            }
        }
        else
        {
            // 鼠标右键按下且摩擦轮就绪，拨弹轮反转
            if (fric_ready && shoot_control.press_r)
            {
                shoot_control.shoot_mode = SHOOT_CONTINUE_BULLET;
                shoot_control.trigger_target_rpm = TRIGGER_REVERSE_MANUAL_RPM;
            }
            // 鼠标左键按下 或 右拨杆上拨，且摩擦轮就绪，拨弹轮转动（连发模式）
            else if (fric_ready && (shoot_control.press_l || switch_is_up(rc_s)))
            {
                shoot_control.shoot_mode = SHOOT_CONTINUE_BULLET;
                shoot_control.trigger_target_rpm = TRIGGER_TARGET_RPM;
            }
            // 停止拨弹
            else if (shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
            {
                shoot_control.shoot_mode = SHOOT_READY_BULLET;
                shoot_control.trigger_target_rpm = 0.0f;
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


