#ifndef __BMI088_H__
#define __BMI088_H__

#include "sys.h"

#define BMI088_ACCEL_ADDRESS 0x18
#define BMI088_GYRO_ADDRESS  0x68
#define BMI088_WHO_AM_I      0x00

/* [FIX] 返回 0=成功，非 0=失败；BMI055/BMI088 由 imu_init 自动识别。 */
uint8_t BMI088_init(void);
uint8_t BMI088_update(float *AX, float *AY, float *AZ,
                      float *GX, float *GY, float *GZ, float *Temperature);
uint8_t BMI088_get_data(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ, int16_t *Tmp);
void BMI088_get_angle(void);

extern volatile uint8_t bmi088_ready;

#endif
