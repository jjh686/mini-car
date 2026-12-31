#include "data.h"
#include "math.h"
#include "sys.h"
#include "usart.h"
#include "delay.h"
#include "led.h"
#include "key.h"
#include "nrf24l01.h"
#include "bmi088.h"
#include "ist8310.h"
#include "imu.h"
#include "pid.h"
#include "iic_hw.h"
#include "iic.h"
#include "motor.h"

/*
 * 纯底盘控制模式(已去掉云台依赖):
 * - 右摇杆 RX / RY: 控制底盘前后/左右平移(无云台坐标旋转偏斜)
 * - 左摇杆 LX:      控制底盘实时左右转向(松手即停)
 * - 左编码器 L:     控制底盘小陀螺持续自转(按左编码器 PA4 一键清零停转)
 */
#define data_kp             120     /* 轮速到 PWM 放大系数 */
#define CHASSIS_LX_GAIN     2       /* 左摇杆转向增益: 满偏±128 -> omega=±256 -> 轮速±77 */
#define CHASSIS_SPIN_GAIN   3       /* 左编码器小陀螺增益: L=±100 -> omega=±300 -> 轮速±90 */

int8_t joy[5] = {0};
float joy_yaw_num = 0.0f;           /* 保留调试观测变量: 当前映射为左摇杆 LX 转向输入 */
int wheel_speeds[4];

uint8_t C_rx_buf[32] = {0};
uint8_t Uart_sand_byte[20] = {0x55,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0xFF};
uint8_t Uart_recv_byte[20] = {0};
volatile uint8_t remote_online = 0;

pid_type_def yaw_gimble_pid;
pid_type_def yaw_chassis_pid;

float yaw_gimble_pos[3]   	  = {1.0f, 0.0f, 0.01f};
float yaw_chassis_pos[3] 	  = {200.0f, 0.0f, 0.0f};
float yaw_output[2] 		  = {0.0f, 0.0f};
float gimble_chassis[2] 	  = {0.0f, 0.0f};

float gimble_yaw = 0.0f;
float gimble_angal = 0.0f;          /* 已去云台, 偏置清零 */
float normal_yaw = 0.0f;

/* IMU 姿态解算变量(保留以支持调试/VOFA) */
float last_angle[3]           = {0.0f, 0.0f, 0.0f};
float INS_angle_filtered[3]   = {0.0f, 0.0f, 0.0f};
float angle_offset[3]         = {0.0f, 0.0f, 0.0f};
float INS_continuous_angle[3] = {0.0f, 0.0f, 0.0f};
float angle_lpf[3]            = {0.0f, 0.0f, 0.0f};
float gyro[3];
float accel[3];
float mag[3];
float temp[2];
float INS_quat[4]             = {0.0f, 0.0f, 0.0f, 0.0f};
float INS_angle[3] 			  = {0.0f, 0.0f, 0.0f};

static int8_t clamp_i8(int val)
{
    if (val > 127)  return 127;
    if (val < -128) return -128;
    return (int8_t)val;
}

void data_init(void)
{
    PID_init(&yaw_gimble_pid, PID_POSITION, yaw_gimble_pos, 300.0f, 300.0f);
    PID_init(&yaw_chassis_pid, PID_POSITION, yaw_chassis_pos, 300.0f, 300.0f);
}

/* 已去掉云台 PID 输出(无云台时不再计算云台跟随 yaw_output[1]) */
void pid_calculate(void)
{
    yaw_output[0] = 0.0f;
    yaw_output[1] = 0.0f;
}

/* 纯底盘遥控解算: 右摇杆平移 + 左摇杆转向 + 左编码器小陀螺 */
void data_change(void)
{
    int16_t enc_l;
    int vx, vy, lx_turn, omega;

    if (!remote_online || C_rx_buf[0] != 0x55 || C_rx_buf[19] != 0xFF)
    {
        joy[0] = 0;
        joy[1] = 0;
        joy[2] = 0;
        joy[3] = 0;
        joy[4] = 0;
        joy_yaw_num = 0.0f;
        MOTOR_PWM_UPDATE(0, 0, 0, 0);
        return;
    }

    /* 解析遥控帧(32字节):
       [1]=key_num, [2]/[13]=左编码器L(小端有符号), [3]=右编码器R,
       [4..5]=左摇杆LX(-128~+128), [8..9]=右摇杆RX, [10..11]=右摇杆RY */
    enc_l = (int16_t)(((uint16_t)C_rx_buf[13] << 8) | C_rx_buf[2]);
    if (enc_l > 100)  enc_l = 100;
    if (enc_l < -100) enc_l = -100;

    vx = (int)roundf(two_uint8_to_float_signed(C_rx_buf[8], C_rx_buf[9]));
    vy = (int)roundf(two_uint8_to_float_signed(C_rx_buf[10], C_rx_buf[11]));
    /* 若实测左摇杆左右转向方向与手感相反, 去掉下面负号即可 */
    lx_turn = -(int)roundf(two_uint8_to_float_signed(C_rx_buf[4], C_rx_buf[5]));

    joy[0] = (int8_t)C_rx_buf[1];
    joy[1] = clamp_i8((int)enc_l);
    joy[2] = (int8_t)C_rx_buf[3];
    joy[3] = clamp_i8(vx);
    joy[4] = clamp_i8(vy);
    joy_yaw_num = (float)lx_turn;

    /* 旋转叠加: 左编码器持续小陀螺 + 左摇杆即时转向 */
    omega = (int)enc_l * CHASSIS_SPIN_GAIN + lx_turn * CHASSIS_LX_GAIN;
    gimble_chassis[0] = (float)vx;
    gimble_chassis[1] = (float)vy;

    OmniKinematics(vx, vy, omega);
}

void uart_sand(void)
{
    /* 已去掉云台通信, 不再通过串口向云台发送控制帧 */
}

void data_print(void)
{
#if VOFA_DEBUG_MODE
    static float gyro_avg_value[3] = {0};
    gyro_avg_value[0] += 0.05f * (gyro[0] - gyro_avg_value[0]);
    gyro_avg_value[1] += 0.05f * (gyro[1] - gyro_avg_value[1]);
    gyro_avg_value[2] += 0.05f * (gyro[2] - gyro_avg_value[2]);

    printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f\n",
        accel[0], accel[1], accel[2],
        gyro_avg_value[0] * 57.2957795f, gyro_avg_value[1] * 57.2957795f, gyro_avg_value[2] * 57.2957795f,
        mag[0], mag[1], mag[2],
        temp[0],
        INS_angle[0], INS_angle[1], INS_angle[2]);
#else
    printf("%.2f,%.2f,%.2f\n", INS_angle[0], INS_angle[1], INS_angle[2]);
#endif
}

void MecanumKinematics(int Vx, int Vy, int omega)
{
    wheel_speeds[0] = Vx - Vy - omega * (LX + LY);
    wheel_speeds[1] = Vx + Vy + omega * (LX + LY);
    wheel_speeds[2] = Vx + Vy - omega * (LX + LY);
    wheel_speeds[3] = Vx - Vy + omega * (LX + LY);

    for (int i = 0; i < 4; i++) {
        if (wheel_speeds[i] > MAX_SPEED) {
            wheel_speeds[i] = MAX_SPEED;
        } else if (wheel_speeds[i] < -MAX_SPEED) {
            wheel_speeds[i] = -MAX_SPEED;
        }
    }
    MOTOR_PWM_UPDATE(data_kp * wheel_speeds[0], data_kp * wheel_speeds[1],
                     data_kp * wheel_speeds[2], data_kp * wheel_speeds[3]);
}

void OmniKinematics(int Vx, int Vy, int omega)
{
    wheel_speeds[0] =  - Vx + Vy - omega * (LX + LY);
    wheel_speeds[1] =    Vx + Vy - omega * (LX + LY);
    wheel_speeds[2] =    Vx - Vy - omega * (LX + LY);
    wheel_speeds[3] =  - Vx - Vy - omega * (LX + LY);

    for (int i = 0; i < 4; i++) {
        if (wheel_speeds[i] > MAX_SPEED) wheel_speeds[i] = MAX_SPEED;
        else if (wheel_speeds[i] < -MAX_SPEED) wheel_speeds[i] = -MAX_SPEED;
    }

    MOTOR_PWM_UPDATE(data_kp * wheel_speeds[0], data_kp * wheel_speeds[1],
                     data_kp * wheel_speeds[2], data_kp * wheel_speeds[3]);
}

void gimbal_to_chassis_speed_compute(float gimbal_vx, float gimbal_vy,
                                     float yaw_rad,
                                     float *chassis_vx, float *chassis_vy)
{
    float cos_yaw = cosf(yaw_rad);
    float sin_yaw = sinf(yaw_rad);

    *chassis_vx = gimbal_vx * cos_yaw - gimbal_vy * sin_yaw;
    *chassis_vy = gimbal_vx * sin_yaw + gimbal_vy * cos_yaw;
}

void float_to_two_uint8_signed(float num, uint8_t* high_byte, uint8_t* low_byte)
{
    if (num > 327.67f) num = 327.67f;
    if (num < -327.68f) num = -327.68f;

    int16_t scaled = (int16_t)(round(num * 100.0f));
    *high_byte = (scaled >> 8) & 0xFF;
    *low_byte = scaled & 0xFF;
}

float two_uint8_to_float_signed(uint8_t high_byte, uint8_t low_byte)
{
    int16_t scaled = (int16_t)((high_byte << 8) | low_byte);
    return (float)scaled / 100.0f;
}

float process_continuous_angle(uint8_t axis, float curr)
{
    float delta = curr - last_angle[axis];
    if (delta < -THRESHOLD) angle_offset[axis] += PI_2;
    else if (delta > THRESHOLD) angle_offset[axis] -= PI_2;
    last_angle[axis] = curr;
    return curr + angle_offset[axis];
}

float low_pass_filter(float input, float *prev_output)
{
    *prev_output = LPF_ALPHA * input + (1.0f - LPF_ALPHA) * (*prev_output);
    return *prev_output;
}

uint8_t frame_sync(uint8_t byte, uint8_t *frame_out)
{
    static uint8_t ring[20];
    static uint8_t w_idx = 0;
    static uint8_t count = 0;

    ring[w_idx] = byte;
    w_idx = (w_idx + 1) % 20;
    if (count < 20) count++;

    if (count >= 20) {
        uint8_t start = w_idx;
        if (ring[start] == 0x55 && ring[(start + 19) % 20] == 0xFF) {
            for (uint8_t i = 0; i < 20; i++) {
                frame_out[i] = ring[(start + i) % 20];
            }
            count = 0;
            return 1;
        }
    }
    return 0;
}

float normalizeAngleRad(float angle)
{
    const float two_pi = 2 * PI;
    const float pi = PI;

    angle = fmodf(angle, two_pi);
    if (angle > pi)
        angle -= two_pi;
    else if (angle < -pi)
        angle += two_pi;

    return angle;
}
