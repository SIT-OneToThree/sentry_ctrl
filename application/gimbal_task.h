/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       gimbal_task.c/h
  * @brief      gimbal control task, because use the euler angle calculated by
  *             gyro sensor, range (-pi,pi), angle set-point must be in this 
  *             range.gimbal has two control mode, gyro mode and enconde mode
  *             gyro mode: use euler angle to control, encond mode: use enconde
  *             angle to control. and has some special mode:cali mode, motionless
  *             mode.
  *             ?????????????????????????????????????????��???-pi,pi??
  *             ????????????????��???????????????????????????????2??
  *             ?????????????????????????????????????????��??????????????
  *             ?????????????????????????��?????????��????????????
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
//pitch speed close-loop PID params, max out and max iout
//pitch ???? PID??????? PID???????????????
#define PITCH_SPEED_PID_KP        3800.0f  // 实测 v47 俯仰静摩擦约 1200 码致 350ms 反相滞后，提刚度加快启停破静摩擦
#define PITCH_SPEED_PID_KI        55.0f    // 提高速度积分配合死区库仑前馈，消除换板高低差滞后
#define PITCH_SPEED_PID_KD        120.0f   // 配套增加微分阻尼抑制超调
#define PITCH_SPEED_PID_MAX_OUT   30000.0f
#define PITCH_SPEED_PID_MAX_IOUT  6000.0f  // 提高积分裕量，确保俯仰上下双方向均能快速消除静差
/* Pitch 重力前馈（GM6020 电压指令码，非反馈力矩电流码）：保持 -9000 确保足够抬头破静摩擦裕量 */
#define PITCH_GRAVITY_FF          (-9000.0f)

//yaw speed close-loop PID params, max out and max iout
//yaw ???? PID??????? PID???????????????
#define YAW_SPEED_PID_KP        7800.0f  // 结合 v47 辨识提速环刚度，压低回扫后震荡与静差
#define YAW_SPEED_PID_KI        25.0f    // 配合库仑前馈快速消除滑环稳态滞后，无回弹过冲
#define YAW_SPEED_PID_KD        220.0f
#define YAW_SPEED_PID_MAX_OUT   30000.0f
/* 惯量加速度前馈 + 滑环粘滞/库仑阻尼力矩前馈（单位：GM6020 电压指令码）：
 * v47 实车辨识 J≈480~502 码/(rad/s²)、滑环库仑摩擦≈800~900 码、USB 滞后 ~18ms：
 * 1) YAW_ACC_FF_GAIN 由 580 降至 500，消除延迟制动过补导致的 -1.13°->+0.93° 欠冲回弹；
 * 2) YAW_COULOMB_FF_MAX 提至 650（仍低于实测静摩擦，vel_ff=0 严格为 0），消除回弹跌零后的滑环卡滞。 */
#define YAW_ACC_FF_GAIN         500.0f
#define YAW_ACC_FF_MAX_OUT      16000.0f
#define YAW_VEL_TORQUE_FF_GAIN  1050.0f
#define YAW_COULOMB_FF_MAX      650.0f
#define YAW_COULOMB_FF_VEL      0.12f
#define YAW_VEL_TORQUE_FF_MAX   4000.0f
#define PITCH_ACC_FF_GAIN       50.0f
#define PITCH_ACC_FF_MAX_OUT    2500.0f
/* Pitch 死区库仑前馈：由无噪声位置误差+速度前馈驱动，死区内严格为 0 零静态抖动，破除 ~1200 码俯仰静摩擦 */
#define PITCH_COULOMB_FF_MAX    850.0f
#define PITCH_COULOMB_FF_DB     0.02f
#define PITCH_COULOMB_FF_VEL    0.08f
/* GM6020 voltage mode: spinning at 8 rad/s needs ~7.2k counts of back-EMF
 * compensation; the old 5000 integral clamp forced an ~8.8 deg steady
 * offset into the outer angle loop. Keep margin above the 8 rad/s need. */
#define YAW_SPEED_PID_MAX_IOUT  12000.0f

//pitch gyro angle close-loop PID params, max out and max iout
//pitch ???? ?????????????? PID??????? PID???????????????
#define PITCH_GYRO_ABSOLUTE_PID_KP 16.5f   // 提高俯仰外环刚度，加快旋转靶高低板切换跟踪
#define PITCH_GYRO_ABSOLUTE_PID_KI 0.0f
#define PITCH_GYRO_ABSOLUTE_PID_KD 0.30f   // 配套增加阻尼抑制超调

#define PITCH_GYRO_ABSOLUTE_PID_MAX_OUT 10.0f
#define PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT 0.0f

//yaw gyro angle close-loop PID params, max out and max iout
//yaw ???? ?????????????? PID??????? PID???????????????
#define YAW_GYRO_ABSOLUTE_PID_KP        13.8f // 配合 500 惯量前馈与 650 库仑前馈提高刚度，将发弹期 p95 压降 42%
#define YAW_GYRO_ABSOLUTE_PID_KI        0.f
#define YAW_GYRO_ABSOLUTE_PID_KD        0.38f // 增强外环速度误差阻尼，压平切板回扫后震荡
#define YAW_GYRO_ABSOLUTE_PID_MAX_OUT   12.0f
#define YAW_GYRO_ABSOLUTE_PID_MAX_IOUT  0.0f
/* 外环 1:1 速度前馈系数：直接叠加到速度设定而不放大外环 D 项，避免 1~2Hz 增益凸峰 */
#define GIMBAL_VEL_FF_GAIN              1.0f

//pitch encode angle close-loop PID params, max out and max iout
//pitch ???? ?????????? PID??????? PID???????????????
#define PITCH_ENCODE_RELATIVE_PID_KP 15.0f
#define PITCH_ENCODE_RELATIVE_PID_KI 0.00f
#define PITCH_ENCODE_RELATIVE_PID_KD 0.0f

#define PITCH_ENCODE_RELATIVE_PID_MAX_OUT 4.0f  // 同上
#define PITCH_ENCODE_RELATIVE_PID_MAX_IOUT 0.0f

//yaw encode angle close-loop PID params, max out and max iout
//yaw ???? ?????????? PID??????? PID???????????????
// USB 云台设定值限速（rad/s）：放开小陀螺期间的视觉接管后，
// 需覆盖 8 rad/s 小陀螺反向补偿并留出跟踪余量；仿真验证 10/20 rad/s 可跟踪。
#define USB_GIMBAL_MAX_RATE 10.0f

#define YAW_ENCODE_RELATIVE_PID_KP        15.0f  // 提高KP，响应更干脆（恢复原值：降增益只降低振荡频率，未消除）
#define YAW_ENCODE_RELATIVE_PID_KI        0.0f
#define YAW_ENCODE_RELATIVE_PID_KD        5.0f   // 增加KD，提供制动力
#define YAW_ENCODE_RELATIVE_PID_MAX_OUT   15.0f // 提高输出限幅
#define YAW_ENCODE_RELATIVE_PID_MAX_IOUT  0.0f


//???????? ??????????
#define GIMBAL_TASK_INIT_TIME 201
//yaw,pitch???????????????????
#define YAW_CHANNEL   2
#define PITCH_CHANNEL 3
#define GIMBAL_MODE_CHANNEL 0

//turn 180??
//???180 ????
#define TURN_KEYBOARD KEY_PRESSED_OFFSET_F
//turn speed
//?????????
#define TURN_SPEED    0.04f
//?????????��???
#define TEST_KEYBOARD KEY_PRESSED_OFFSET_R
//rocker value deadband
//????????????????????????????????????��????????????
#define RC_DEADBAND   10


#define YAW_RC_SEN   -0.000006f
#define PITCH_RC_SEN  -0.000006f //0.005

#define YAW_MOUSE_SEN   0.00005f
#define PITCH_MOUSE_SEN 0.00015f

#define YAW_ENCODE_SEN    0.01f
#define PITCH_ENCODE_SEN  0.01f

#define GIMBAL_CONTROL_TIME 1

//test mode, 0 close, 1 open
//????????? ???? 0 ?????��?????
#define GIMBAL_TEST_MODE 0

#define PITCH_TURN  0  //????????1???? 0????
#define YAW_TURN    0 //??????0???? 1????
                                           
//?????????????????
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191
//????????????????????????,?????????��???????????????????6s?????????????
#define GIMBAL_INIT_ANGLE_ERROR     0.1f
#define GIMBAL_INIT_STOP_TIME       200
#define GIMBAL_INIT_TIME            6000
#define GIMBAL_CALI_REDUNDANT_ANGLE 0.1f
//??????????????????????????????
#define GIMBAL_INIT_PITCH_SPEED     0.004f
#define GIMBAL_INIT_YAW_SPEED       0.005f

#define INIT_YAW_SET    0.0f
#define INIT_PITCH_SET  0.0f

//???��????????????????????????????????????????��???
#define GIMBAL_CALI_MOTOR_SET   9000
#define GIMBAL_CALI_STEP_TIME   2000
#define GIMBAL_CALI_GYRO_LIMIT  0.1f

#define GIMBAL_CALI_PITCH_MAX_STEP  1
#define GIMBAL_CALI_PITCH_MIN_STEP  2
#define GIMBAL_CALI_YAW_MAX_STEP    3
#define GIMBAL_CALI_YAW_MIN_STEP    4

#define GIMBAL_CALI_START_STEP  GIMBAL_CALI_PITCH_MAX_STEP
#define GIMBAL_CALI_END_STEP    5

//?��???????????????????????????????��?????????yaw?????????????????
#define GIMBAL_MOTIONLESS_RC_DEADLINE 10
#define GIMBAL_MOTIONLESS_TIME_MAX    3000

//????????????????
#ifndef MOTOR_ECD_TO_RAD
#define MOTOR_ECD_TO_RAD 0.000766990394f //      2*  PI  /8192
#endif

typedef enum
{
    GIMBAL_MOTOR_RAW = 0, //??????????
    GIMBAL_MOTOR_GYRO,    //??????????????
    GIMBAL_MOTOR_ENCONDE, //??????????????
} gimbal_motor_mode_e;

typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 set;
    fp32 get;
    fp32 err;

    fp32 max_out;
    fp32 max_iout;

    fp32 Pout;
    fp32 Iout;
    fp32 Dout;

    fp32 out;
} gimbal_PID_t;

typedef struct
{
    const motor_measure_t *gimbal_motor_measure;
    gimbal_PID_t gimbal_motor_absolute_angle_pid;
    gimbal_PID_t gimbal_motor_relative_angle_pid;
    pid_type_def gimbal_motor_gyro_pid;
    gimbal_motor_mode_e gimbal_motor_mode;
    gimbal_motor_mode_e last_gimbal_motor_mode;
    uint16_t offset_ecd;
    fp32 max_relative_angle; //rad
    fp32 min_relative_angle; //rad

    fp32 relative_angle;     //rad
    fp32 relative_angle_set; //rad
    fp32 absolute_angle;     //rad
    fp32 absolute_angle_set; //rad
    fp32 motor_gyro;         //rad/s
    fp32 motor_gyro_set;
    fp32 vel_ff;             //rad/s, 上位机规划速度前馈
    fp32 acc_ff;             //rad/s^2, 上位机规划加速度前馈
    fp32 motor_speed;
    fp32 raw_cmd_current;
    fp32 current_set;
    int16_t given_current;

} gimbal_motor_t;

typedef struct
{
    fp32 max_yaw;
    fp32 min_yaw;
    fp32 max_pitch;
    fp32 min_pitch;
    uint16_t max_yaw_ecd;
    uint16_t min_yaw_ecd;
    uint16_t max_pitch_ecd;
    uint16_t min_pitch_ecd;
    uint8_t step;
} gimbal_step_cali_t;

typedef struct
{
    const RC_ctrl_t *gimbal_rc_ctrl;
    const fp32 *gimbal_INT_angle_point;
    const fp32 *gimbal_INT_gyro_point;
    gimbal_motor_t gimbal_yaw_motor;
    gimbal_motor_t gimbal_pitch_motor;
    gimbal_step_cali_t gimbal_cali;
} gimbal_control_t;

/**
  * @brief          return yaw motor data point
  * @param[in]      none
  * @retval         yaw motor data point
  */
/**
  * @brief          ????yaw ??????????
  * @param[in]      none
  * @retval         yaw??????
  */
extern const gimbal_motor_t *get_yaw_motor_point(void);

/**
  * @brief          return pitch motor data point
  * @param[in]      none
  * @retval         pitch motor data point
  */
/**
  * @brief          ????pitch ??????????
  * @param[in]      none
  * @retval         pitch
  */
extern const gimbal_motor_t *get_pitch_motor_point(void);

/**
  * @brief          gimbal task, osDelay GIMBAL_CONTROL_TIME (1ms) 
  * @param[in]      pvParameters: null
  * @retval         none
  */
/**
  * @brief          ????????? GIMBAL_CONTROL_TIME 1ms
  * @param[in]      pvParameters: ??
  * @retval         none
  */

extern void gimbal_task(void const *pvParameters);

/**
  * @brief          gimbal cali calculate, return motor offset encode, max and min relative angle
  * @param[out]     yaw_offse:yaw middle place encode
  * @param[out]     pitch_offset:pitch place encode
  * @param[out]     max_yaw:yaw max relative angle
  * @param[out]     min_yaw:yaw min relative angle
  * @param[out]     max_yaw:pitch max relative angle
  * @param[out]     min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          ???��???????��?????????,??? ??��?????
  * @param[out]     yaw ??? ???
  * @param[out]     pitch ??? ???
  * @param[out]     yaw ???????? ???
  * @param[out]     yaw ??��????? ???
  * @param[out]     pitch ???????? ???
  * @param[out]     pitch ??��????? ???
  * @retval         ????1 ???????��????? ????0 ????�ħ�???
  * @waring         ???????????gimbal_control ????????????????????????????????
  */
extern bool_t cmd_cali_gimbal_hook(uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch);

/**
  * @brief          gimbal cali data, set motor offset encode, max and min relative angle
  * @param[in]      yaw_offse:yaw middle place encode
  * @param[in]      pitch_offset:pitch place encode
  * @param[in]      max_yaw:yaw max relative angle
  * @param[in]      min_yaw:yaw min relative angle
  * @param[in]      max_yaw:pitch max relative angle
  * @param[in]      min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          ???��????????��??????????????��????��?????
  * @param[in]      yaw_offse:yaw ???
  * @param[in]      pitch_offset:pitch ???
  * @param[in]      max_yaw:max_yaw:yaw ????????
  * @param[in]      min_yaw:yaw ??��?????
  * @param[in]      max_yaw:pitch ????????
  * @param[in]      min_yaw:pitch ??��?????
  * @retval         ?????
  * @waring         ???????????gimbal_control ????????????????????????????????
  */
extern void set_cali_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch);
#endif
