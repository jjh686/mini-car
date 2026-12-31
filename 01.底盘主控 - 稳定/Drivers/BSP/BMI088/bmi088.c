#include "bmi088.h"
#include "usart.h"
#include "delay.h"
#include "iic.h"
#include "math.h"

/* 现有单位：加速度 m/s^2，角速度 rad/s。 */
#define BMI088_ACCEL_3G_SEN  0.0008974358974f
#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f

volatile uint8_t bmi088_ready = 0U;
/* [FIX] 加速度计 I2C 地址可能是 0x18 或 0x19，初始化时探测。 */
static uint8_t bmi088_accel_address = BMI088_ACCEL_ADDRESS;
float AX, AY, AZ;
float GX, GY, GZ;
float Temperature;

void BMI088_get_angle(void)
{
    (void)BMI088_update(&AX, &AY, &AZ, &GX, &GY, &GZ, &Temperature);
}

uint8_t BMI088_update(float *AX, float *AY, float *AZ,
                      float *GX, float *GY, float *GZ, float *Temperature)
{
    int16_t ax = 0;
    int16_t ay = 0;
    int16_t az = 0;
    int16_t gx = 0;
    int16_t gy = 0;
    int16_t gz = 0;
    int16_t temp = 0;

    if (BMI088_get_data(&ax, &ay, &az, &gx, &gy, &gz, &temp) != 0U)
    {
        return 1;
    }

    *AX = (float)ax * BMI088_ACCEL_3G_SEN;
    *AY = (float)ay * BMI088_ACCEL_3G_SEN;
    *AZ = (float)az * BMI088_ACCEL_3G_SEN;
    *GX = (float)gx * BMI088_GYRO_2000_SEN;
    *GY = (float)gy * BMI088_GYRO_2000_SEN;
    *GZ = (float)gz * BMI088_GYRO_2000_SEN;
    /* [FIX] 温度原始值为 11 位有符号数，>1023 时需要按补码转换为负温度。 */
    if (temp > 1023)
    {
        temp -= 2048;
    }
    *Temperature = (float)temp * 0.125f + 23.0f;
    return 0;
}

uint8_t BMI088_get_data(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                        int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ, int16_t *Tmp)
{
    uint8_t buf[6] = {0};

    if (iic_read_len(bmi088_accel_address, 0x12, buf, 6) != 0U)
    {
        return 1;
    }
    *AccX = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    *AccY = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    *AccZ = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    if (iic_read_len(BMI088_GYRO_ADDRESS, 0x02, buf, 6) != 0U)
    {
        return 1;
    }
    *GyroX = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    *GyroY = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    *GyroZ = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    /* 温度只用于调试，读取失败不影响姿态。 */
    if (iic_read_len(bmi088_accel_address, 0x22, buf, 2) == 0U)
    {
        *Tmp = (int16_t)(((uint16_t)buf[0] << 3) | (buf[1] >> 5));
    }
    else
    {
        *Tmp = 0;
    }
    return 0;
}

uint8_t BMI088_init(void)
{
    bmi088_ready = 0U;

    /* [FIX] 先在 0x18 / 0x19 探测加速度计，再用 ID 区分 BMI088 和 BMI055。 */
    if (iic_read_register(0x18, BMI088_WHO_AM_I) == 0x1E)
    {
        bmi088_accel_address = 0x18;
    }
    else if (iic_read_register(0x19, BMI088_WHO_AM_I) == 0x1E)
    {
        bmi088_accel_address = 0x19;
    }
    else
    {
        return 1;
    }
    if (iic_read_register(BMI088_GYRO_ADDRESS, BMI088_WHO_AM_I) != 0x0F)
    {
        return 1;
    }

    /* [FIX] 加速度计复位/上电模式切换需要足够长的等待时间；等待过短会导致配置丢失、加速度数据全 0。 */
    iic_write_register(bmi088_accel_address, 0x7E, 0xB6);
    delay_ms(80);
    iic_write_register(bmi088_accel_address, 0x7D, 0x04);
    delay_ms(80);
    iic_write_register(bmi088_accel_address, 0x7C, 0x00);
    delay_ms(80);
    iic_write_register(bmi088_accel_address, 0x6D, 0x00);
    iic_write_register(bmi088_accel_address, 0x41, 0x00); /* +/-3g */
    iic_write_register(bmi088_accel_address, 0x40, 0xAA); /* normal BW, 400Hz */
    delay_ms(20);

    iic_write_register(BMI088_GYRO_ADDRESS, 0x14, 0xB6);
    delay_ms(40);
    iic_write_register(BMI088_GYRO_ADDRESS, 0x11, 0x00);
    iic_write_register(BMI088_GYRO_ADDRESS, 0x0F, 0x00);
    iic_write_register(BMI088_GYRO_ADDRESS, 0x10, 0x00);
    iic_write_register(BMI088_GYRO_ADDRESS, 0x15, 0x00);
    delay_ms(10);

    if (iic_read_register(bmi088_accel_address, BMI088_WHO_AM_I) != 0x1E)
    {
        return 1;
    }
    if (iic_read_register(BMI088_GYRO_ADDRESS, BMI088_WHO_AM_I) != 0x0F)
    {
        return 1;
    }

    bmi088_ready = 1U;
    return 0;
}
