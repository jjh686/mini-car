#ifndef __DATA_H
#define __DATA_H
#include "sys.h"

/*
 * 【底盘控制公共参数】VOFA_DEBUG_MODE 控制诊断/正常车辆模式；LX、LY 是底盘几何尺寸；
 * MAX_SPEED 是运动学限幅；LPF_ALPHA 是姿态低通滤波系数。修改前先记录原值。
 */

/*
 * 调试模式开关：
 * 1 = VOFA 调试模式，串口输出 IMU/角度/传感器信息，用于调试；
 * 0 = 正常车辆通信模式，输出控制数据给车体。
 *
 * 若车不动、串口输出很乱，先确认这里是否被误改。
 */
 //VOFA_DEBUG_MODE 1 为串口诊断模式，0 为正常的车辆运动模式
#define VOFA_DEBUG_MODE 0


/*
 * 底盘几何参数：
 * LX / LY 表示轮距/轴距半尺寸，影响麦轮速度解算；
 * MAX_SPEED 是底盘最大速度限幅，超出后会被裁剪。
 *
 * 这是最常见的调车参数之一：如果底盘“转不过来”或“顶着不动”，先检查这里。
 */
#define LX 0.15f   // 轮距/轴距的一半尺寸（米）
#define LY 0.15f   // 轮距/轴距的Y方向半尺寸（米）
#define MAX_SPEED 100  // 速度上限，单位是控制量，不代表真实 m/s
// 底盘尺寸参数，单位为米。

#define PI          3.1415926f
#define PI_2        (2 * PI)
#define THRESHOLD   (PI - 0.1f)
#define LPF_ALPHA 0.15f  // 低通滤波系数建议在 0.05～0.3 之间调整；越小越平滑，延迟也越大。

#define DEG2RAD(deg) ((deg) * M_PI / 180.0)
#define RAD2DEG(rad) ((rad) * 180.0 / M_PI)


extern uint8_t C_rx_buf[32];
extern uint8_t Uart_recv_byte[20];
extern volatile uint8_t remote_online;

extern float INS_angle_filtered[3];
extern float angle_lpf[3];
extern float last_angle[3];
extern float angle_offset[3];
extern float INS_continuous_angle[3];

extern float gyro[3];
extern float accel[3];
extern float mag[3];
extern float temp[2];
extern float INS_quat[4];
extern float INS_angle[3];


void gimbal_to_chassis_speed_compute(float gimbal_vx, float gimbal_vy, float yaw_rad,float *chassis_vx, float *chassis_vy);
void MecanumKinematics(int Vx, int Vy, int omega);
void OmniKinematics(int Vx, int Vy, int omega);
void float_to_two_uint8_signed(float num, uint8_t* high_byte, uint8_t* low_byte);
float two_uint8_to_float_signed(uint8_t high_byte, uint8_t low_byte);

void data_change(void);
void pid_calculate(void);
void data_print(void);

float process_continuous_angle(uint8_t axis, float curr);
float low_pass_filter(float input, float *prev_output) ;
uint8_t frame_sync(uint8_t byte, uint8_t *frame_out);
float normalizeAngleRad(float angle);
void data_init(void);
void uart_sand(void);
#endif


