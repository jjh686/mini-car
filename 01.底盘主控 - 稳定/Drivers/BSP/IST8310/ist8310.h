#ifndef __IST8310_H__
#define __IST8310_H__

#include "sys.h"

/* IST8310 三轴磁力计：BMI055 + IST8310 + BMP280 即常见的十轴组合。 */
#define IST8310_ADDRESS             0x0E
#define IST8310_WHO_AM_I            0x00
#define IST8310_WHO_AM_I_VALUE      0x10

/* [FIX] 初始化/读取均返回状态：0=成功，非 0=失败。 */
uint8_t ist8310_init(void);
uint8_t ist8310_update(float *ax, float *ay, float *az, float *tmp);
uint8_t ist8310_get_data(int16_t *AccX, int16_t *AccY, int16_t *AccZ, int16_t *TEMP);
void ist8310_get_angal(void);

/* [FIX] 初始化成功标志，供 imu.c 决定是否融合磁力计。 */
extern volatile uint8_t ist8310_ready;

#endif
