#include "bmi055.h"
#include "usart.h"
#include "delay.h"
#include "iic.h"
#include "math.h"

// 官方手册标准灵敏度
#define BMI055_ACCEL_2G_SEN  0.0009765625f
#define BMI055_ACCEL_4G_SEN  0.001953125f
#define BMI055_ACCEL_8G_SEN  0.00390625f
#define BMI055_ACCEL_16G_SEN 0.0078125f

#define BMI055_GYRO_2000_SEN 0.06103515625f
#define BMI055_GYRO_1000_SEN 0.030517578125f
#define BMI055_GYRO_500_SEN  0.0152587890625f
#define BMI055_GYRO_250_SEN  0.00762939453125f
#define BMI055_GYRO_125_SEN  0.003814697265625f

volatile uint8_t bmi055_ready = 0U;

uint8_t BMI055_update(float *AX,float *AY,float *AZ,float *GX,float *GY,float *GZ,float *Temperature)
{
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;
    int16_t temp_raw = 0;

    /* [FIX] 读取失败直接返回，不能用全 0 数据继续做姿态解算。 */
    if (BMI055_get_data(&ax, &ay, &az, &gx, &gy, &gz, &temp_raw) != 0)
    {
        return 1;
    }

    // 加速度计：12位数据，左对齐存放在16位变量中
    // 直接右移4位利用 int16_t 的算术右移特性保持符号位
    *AX = (float)(ax >> 4) * BMI055_ACCEL_4G_SEN;
    *AY = (float)(ay >> 4) * BMI055_ACCEL_4G_SEN;
    *AZ = (float)(az >> 4) * BMI055_ACCEL_4G_SEN;

    // 陀螺仪：16位数据，直接计算
    *GX = (float)gx * BMI055_GYRO_2000_SEN;
    *GY = (float)gy * BMI055_GYRO_2000_SEN;
    *GZ = (float)gz * BMI055_GYRO_2000_SEN;

    // 温度：单位为 0.5 K/LSB，中心值 23°C (0x00 = 23°C)
    // 需要强制转换为 int8_t 处理补码
    *Temperature = (float)((int8_t)temp_raw) * 0.5f + 23.0f;

    return 0;
}

uint8_t BMI055_get_data(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ, int16_t *Tmp)
{
    uint8_t buf[6] = {0};

    // 加速度计数据寄存器 0x02-0x07 (LSB 在前)
    if (iic_read_len(BMI055_ACCEL_ADDRESS, 0x02, buf, 6) != 0)
    {
        return 1;
    }
    *AccX = (int16_t)((buf[1] << 8) | buf[0]);
    *AccY = (int16_t)((buf[3] << 8) | buf[2]);
    *AccZ = (int16_t)((buf[5] << 8) | buf[4]);

    // 陀螺仪数据寄存器 0x02-0x07
    if (iic_read_len(BMI055_GYRO_ADDRESS, 0x02, buf, 6) != 0)
    {
        return 1;
    }
    *GyroX = (int16_t)((buf[1] << 8) | buf[0]);
    *GyroY = (int16_t)((buf[3] << 8) | buf[2]);
    *GyroZ = (int16_t)((buf[5] << 8) | buf[4]);

    // [FIX] 温度只用于显示，读取失败不能把加速度和角速度一起判为无效。
    if (iic_read_len(BMI055_ACCEL_ADDRESS, 0x08, buf, 1) != 0)
    {
        *Tmp = 0;
        return 0;
    }
    *Tmp = (int16_t)buf[0];

    return 0;
}

uint8_t BMI055_init(void)
{
    bmi055_ready = 0U;

    /* [FIX] 先读 ID 再写寄存器：BMI088 与 BMI055 地址相同，不能把 055 配置写进 088。 */
    if (iic_read_register(BMI055_ACCEL_ADDRESS, BMI055_WHO_AM_I) != 0xFA)
    {
        return 1;
    }
    if (iic_read_register(BMI055_GYRO_ADDRESS, BMI055_WHO_AM_I) != 0x0F)
    {
        return 1;
    }

    // 加速度计初始化
    iic_write_register(BMI055_ACCEL_ADDRESS, 0x7E, 0xB6);  // Soft Reset
    delay_ms(10);

    iic_write_register(BMI055_ACCEL_ADDRESS, 0x0F, 0x05);  // Range: ±4g
    iic_write_register(BMI055_ACCEL_ADDRESS, 0x10, 0x0F);  // BW: 1000Hz (Filter)
    iic_write_register(BMI055_ACCEL_ADDRESS, 0x11, 0x00);  // Normal Mode
    delay_ms(1);

    // 陀螺仪初始化
    iic_write_register(BMI055_GYRO_ADDRESS, 0x14, 0xB6);  // Soft Reset
    delay_ms(50);

    iic_write_register(BMI055_GYRO_ADDRESS, 0x0F, 0x00);  // Range: ±2000dps
    iic_write_register(BMI055_GYRO_ADDRESS, 0x10, 0x01);  // 2000Hz ODR
    iic_write_register(BMI055_GYRO_ADDRESS, 0x11, 0x00);  // Normal Mode
    delay_ms(10);

    /* [FIX] 读芯片 ID 判断 BMI055 是否真的在线；失败时 main 继续运行，不阻塞底盘。 */
    if (iic_read_register(BMI055_ACCEL_ADDRESS, BMI055_WHO_AM_I) != 0xFA)
    {
        return 1;
    }

    if (iic_read_register(BMI055_GYRO_ADDRESS, BMI055_WHO_AM_I) != 0x0F)
    {
        return 1;
    }

    bmi055_ready = 1U;
    return 0;
}
