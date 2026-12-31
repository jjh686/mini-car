#ifndef PID_H
#define PID_H
#include "sys.h"

/* 把 input 限制在 -max 到 +max 之间，防止 PID 输出过大。 */
#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }
	
enum PID_MODE
{
    PID_POSITION = 0, /* 位置式 PID：直接计算完整输出。 */
    PID_DELTA          /* 增量式 PID：计算本次输出变化量。 */
};

/* PID 控制器的参数、目标、反馈、输出和历史误差。 */
typedef struct
{
    uint8_t mode;
    /* PID 三个增益参数。 */
    float Kp;
    float Ki;
    float Kd;

    float max_out;  /* PID 总输出上限。 */
    float max_iout; /* PID 积分项上限。 */

    float set;      /* 目标值。 */
    float fdb;      /* 反馈值，也就是当前实际值。 */

    float out;      /* PID 最终输出。 */
    float Pout;     /* 比例项输出。 */
    float Iout;     /* 积分项输出。 */
    float Dout;     /* 微分项输出。 */
    float Dbuf[3];  /* 微分计算使用的历史误差变化量。 */
    float error[3]; /* 当前、上次和上上次误差。 */

} pid_type_def;

void PID_init(pid_type_def *pid, uint8_t mode, const float PID[3], float max_out, float max_iout);
float PID_calc(pid_type_def *pid, float ref, float set);
extern void PID_clear(pid_type_def *pid);

#endif
