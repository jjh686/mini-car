#ifndef __IMU_H
#define __IMU_H

#include "sys.h"

/* [FIX] IMU 数据是否可用于 yaw 闭环；0 表示六轴/磁力计均未准备好。 */
extern volatile uint8_t imu_data_valid;
/* [FIX] 本次姿态更新是否真正融合了 IST8310 磁力计。 */
extern volatile uint8_t imu_mag_valid;

void AHRS_init(float quat[4], float accel[3], float mag[3]);
void AHRS_update(float quat[4], float time, float gyro[3], float accel[3], float mag[3]);
void get_angle(float q[4], float *yaw, float *pitch, float *roll);
void imu_updata(void);
void imu_init(void);

#endif
