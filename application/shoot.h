/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       shoot.c/h
  * @brief      ������ܡ�?
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. ���?
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef SHOOT_H
#define SHOOT_H
#include "struct_typedef.h"

#include "CAN_receive.h"
#include "gimbal_task.h"
#include "remote_control.h"
#include "user_lib.h"



//������俪��ͨ������?
#define SHOOT_RC_MODE_CHANNEL       1
//��̨ģʽʹ�õĿ���ͨ��

#define SHOOT_CONTROL_TIME          GIMBAL_CONTROL_TIME

#define SHOOT_FRIC_PWM_ADD_VALUE    300.0f

/* Friction wheels: M3508 + C620 on CAN2 (ESC IDs 3/4), 1 kHz rpm-domain PI + boost. */
#define FRIC_MAX_RPM                5000.0f
#define FRIC_BREAKAWAY_RPM          800.0f    /* soft FOC breakaway zone */
#define FRIC_BREAKAWAY_ACCEL_RPMS   4000.0f   /* 0 -> 800 rpm in 0.20 s (no cold stall) */
#define FRIC_BREAKAWAY_CMD_MAX      4500.0f   /* cap standstill breakaway current ~5.5 A */
#define FRIC_RAMP_ACCEL_RPMS        10000.0f  /* 800 -> 5000 rpm in 0.42 s (total ~0.62 s) */
#define FRIC_READY_RPM              (FRIC_MAX_RPM * 0.5f)
#define FRIC_READY_ERR_RPM          400.0f    /* |target-rpm| & |L-R| <= 400 rpm */
#define FRIC_READY_HOLD_MS          35U       /* hold 35 ms before permitting trigger */
#define FRIC_DROP_REVOKE_RATIO      0.5f      /* revoke trigger if < 50% target (2500 rpm) */
#define FRIC_OVER_SPEED_RPM         8500.0f
#define FRIC_OVER_TEMP_C            60U
#define FRIC_MIN_CONTROL_RPM        50.0f
#define FRIC_RPM_TO_RADPS           0.1047197551196597746f
#define FRIC_MOTOR1_DIR             1.0f
#define FRIC_MOTOR2_DIR             -1.0f
/* rpm-domain PI: counts/rpm and counts/(rpm*s) with clamping anti-windup */
#define FRIC_PI_KP                  3.0f
#define FRIC_PI_KI                  18.0f
#define FRIC_CMD_MAX                16000.0f
#define FRIC_SYNC_FF_KP             0.45f     /* current ff: sign * 0.45 * (other - self) */
#define FRIC_SYNC_FF_MAX            2500.0f
/* Shot speed-drop feedforward boost */
#define FRIC_ACCEL_TAU_MS           4.0f
#define FRIC_DROP_ACCEL_THRESH      3000.0f   /* rpm/s deceleration trigger */
#define FRIC_BOOST_GAIN             0.06f     /* counts / (rpm/s) */
#define FRIC_BOOST_MAX              600.0f    /* counts (trimmed to prevent 4500rpm overshoot) */
#define FRIC_BOOST_MAX_MS           6U        /* match ~4-6 ms bullet dwell in wheels */
#define SHOOT_FEEDBACK_TIMEOUT_MS   15U       /* 15 ms CAN feedback timeout */


//���Ħ���ּ���� �ر�
#define SHOOT_ON_KEYBOARD           KEY_PRESSED_OFFSET_Q
#define SHOOT_OFF_KEYBOARD          KEY_PRESSED_OFFSET_E

//�����ɺ� �ӵ�����ȥ���ж�ʱ�䣬�Է��󴥷�
#define SHOOT_DONE_KEY_OFF_TIME     15
//��곤���ж�?
#define PRESS_LONG_TIME             400
//ң����������ش��µ�һ��ʱ��� ���������ӵ� �����嵥
#define RC_S_LONG_TIME              2000
//Ħ���ָ��� ���� ʱ��
//Ħ���ָ���ģʽ��ɾ��
//�����������ֵ���?
#define HALF_ECD_RANGE              4096
#define ECD_RANGE                   8191
//���rmp �仯�� ��ת�ٶȵı���
#define MOTOR_RPM_TO_SPEED          0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE          0.000021305288720633905968306772076277f
#define FULL_COUNT                  18
//�����ٶ�
#define TRIGGER_SPEED               7.0f
#define CONTINUE_TRIGGER_SPEED      20.0f
#define READY_TRIGGER_SPEED         5.0f

#define KEY_OFF_JUGUE_TIME          500
#define SWITCH_TRIGGER_ON           0
#define SWITCH_TRIGGER_OFF          1

//����ʱ�� �Լ���תʱ��
#define BLOCK_TRIGGER_SPEED         1.0f
#define BLOCK_TIME                  700
#define REVERSE_TIME                500
#define REVERSE_SPEED_LIMIT         13.0f

#define PI_FOUR                     0.78539816339744830961566084581988f
#define PI_TEN                      0.314f

//�����ֵ��PID
#define TRIGGER_ANGLE_PID_KP        800.0f
#define TRIGGER_ANGLE_PID_KI        0.5f
#define TRIGGER_ANGLE_PID_KD        0.0f

/* Trigger M2006 + C610 (36:1): 1 kHz rotor-rpm PI + unjam + stop-brake pullback */
#define TRIGGER_TARGET_RPM          4500.0f   /* dial 125 rpm (~16.7 rps for 8-slot) */
#define TRIGGER_REVERSE_MANUAL_RPM  (-1400.0f)
#define TRIGGER_RAMP_ACCEL_RPMS     120000.0f /* 0 -> 4500 rpm in 37.5 ms */
#define TRIGGER_PI_KP               12.0f     /* counts / rpm */
#define TRIGGER_PI_KI               120.0f    /* counts / (rpm*s) */
#define TRIGGER_CURRENT_LIMIT       10000.0f  /* full C610 10 A torque */
#define TRIGGER_OVER_SPEED_RPM      5500.0f

/* Auto-unjam policy */
#define TRIGGER_JAM_RPM             120.0f
#define TRIGGER_JAM_CMD             8500.0f
#define TRIGGER_JAM_TIME_MS         250U
#define TRIGGER_UNJAM_RPM           (-3600.0f)
#define TRIGGER_UNJAM_TIME_MS       220U
#define TRIGGER_UNJAM_MAX_RETRY     8U
#define TRIGGER_UNJAM_RECOVER_RPM   500.0f

/* Stop-fire micro-pullback (-350rpm/22ms = -1.3deg dial relief: stops 200-305ms chute creep without lag) */
#define TRIGGER_BRAKE_TIME_MS       22U
#define TRIGGER_BRAKE_RPM           (-350.0f)
#define TRIGGER_BRAKE_KP            12.0f
#define TRIGGER_HOLD_DAMP_KP        12.0f
#define TRIGGER_HOLD_DEADBAND_RPM   5.0f

#define TRIGGER_BULLET_PID_MAX_OUT  TRIGGER_CURRENT_LIMIT
#define TRIGGER_BULLET_PID_MAX_IOUT TRIGGER_CURRENT_LIMIT
#define TRIGGER_READY_PID_MAX_OUT   TRIGGER_CURRENT_LIMIT
#define TRIGGER_READY_PID_MAX_IOUT  TRIGGER_CURRENT_LIMIT

#define SHOOT_HEAT_REMAIN_VALUE     20

typedef enum
{
    SHOOT_STOP = 0,
    SHOOT_READY_FRIC,
    SHOOT_READY_BULLET,
    SHOOT_READY,
    SHOOT_BULLET,
    SHOOT_CONTINUE_BULLET,
    SHOOT_DONE,
} shoot_mode_e;


typedef struct
{
    shoot_mode_e shoot_mode;
    const RC_ctrl_t *shoot_rc;
    const motor_measure_t *shoot_motor_measure;
    ramp_function_source_t fric1_ramp;
    uint16_t fric_pwm1;
    ramp_function_source_t fric2_ramp;
    uint16_t fric_pwm2;
    pid_type_def trigger_motor_pid;
    fp32 trigger_speed_set;
    fp32 speed;
    fp32 speed_set;
    fp32 angle;
    fp32 set_angle;
    int16_t given_current;
    int8_t ecd_count;

    bool_t press_l;
    bool_t press_r;
    bool_t last_press_l;
    bool_t last_press_r;
    uint16_t press_l_time;
    uint16_t press_r_time;
    uint16_t rc_s_time;

    uint16_t block_time;
    uint16_t reverse_time;
    uint16_t current_block_time;   /* current stall counter */
    bool_t move_flag;

    bool_t key;
    uint8_t key_time;

    uint16_t heat_limit;
    uint16_t heat;

    uint8_t trigger_motor_was_offline;  // 拨弹轮上一帧是否离�?
    uint8_t fric_need_restart;          // 摩擦轮需要重启标�?
    pid_type_def fric_speed_pid[2];
    int16_t fric_current[2];
    fp32 fric_target_rpm[2];
    uint8_t fric_was_offline;
    /* New rpm-domain friction wheel PI + drop-boost + readiness states */
    fp32 fric_ramp_rpm;
    fp32 fric_iout[2];
    fp32 fric_last_fwd_rpm[2];
    fp32 fric_accel_filt[2];
    uint16_t fric_boost_ms[2];
    uint8_t fric_boost_latched[2];
    uint16_t fric_ready_ms;
    uint8_t fric_ready;
    uint8_t fric_fault;
    /* New rotor-rpm trigger PI + unjam + stop-brake pullback states */
    fp32 trigger_target_rpm;
    fp32 trigger_ramp_rpm;
    fp32 trigger_iout;
    int16_t trigger_last_cmd;
    uint16_t trigger_jam_ms;
    uint16_t trigger_unjam_ms;
    uint8_t trigger_unjam_retry;
    uint8_t trigger_jam_locked;
    uint16_t trigger_brake_ms;
    uint8_t trigger_was_firing;
} shoot_control_t;

//�����������̨ʹ��ͬһ��can��id��Ҳ�����������̨������ִ��?
extern void shoot_init(void);
extern int16_t shoot_control_loop(void);
extern const shoot_control_t *get_shoot_control_point(void);

#endif
