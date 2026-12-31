#ifndef  __ENCODER_H__
#define  __ENCODER_H__
#include "sys.h"
void encoder_init(void);
int16_t encoder_r(void);   /* 右编码器PB6/PB7: 0~100环形, 顺时针增/逆时针从0回绕到100减 */
int16_t encoder_l(void);   /* 左编码器PA6/PA7: -100~100, 正转正/反转负, 按键PA4清零 */
void encoder_key_scan(void);   /* 左编码器按键PA4扫描, 数据任务每2ms调用 */
void encoder_l_reset(void);    /* L清零 */
#endif

