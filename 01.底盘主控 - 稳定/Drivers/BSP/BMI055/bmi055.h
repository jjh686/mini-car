#ifndef __BMI055_H__
#define __BMI055_H__

#include "sys.h"

#define BMI055_ACCEL_ADDRESS 0x18	//加速度计
#define BMI055_GYRO_ADDRESS  0x68	//陀螺仪

#define BMI055_WHO_AM_I      0x00

/* [FIX] 返回 0=成功，非 0=失败，供 imu.c 判断是否更新姿态。 */
uint8_t BMI055_init(void);
uint8_t BMI055_update(float *AX,float *AY,float *AZ,float *GX,float *GY,float *GZ,float *Temperature);
uint8_t BMI055_get_data(int16_t *AccX, int16_t *AccY, int16_t *AccZ,\
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ, int16_t *Tmp);
float calculateTemperature(void);

/* [FIX] BMI055 初始化成功标志。 */
extern volatile uint8_t bmi055_ready;
#endif
