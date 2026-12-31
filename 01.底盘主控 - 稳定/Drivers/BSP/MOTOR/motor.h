#ifndef  __MOTOR_H__
#define  __MOTOR_H__
#include "sys.h"
void motor_init(void);
void pwm_init(uint16_t arr,uint16_t psc);
void EN_init(void);
void EN_close(void);
void EN_open(void);
void MOTOR_PWM_UPDATE(int val1,int val2,int val3,int val4);

void encoder_init(void);
void motor_speed_control_update(void);

extern volatile int32_t motor_target_pwm[4];
extern volatile int16_t motor_encoder_delta[4];
extern volatile int16_t motor_speed_feedback[4];
#endif
