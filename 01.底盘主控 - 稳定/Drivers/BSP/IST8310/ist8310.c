#include "ist8310.h"
#include "usart.h"
#include "delay.h"
#include "iic.h"

#define MAG_SEN 0.3f

/*
 * [FIX] 轴方向和安装方向修正。
 * 当前按十轴模块与 BMI055 同向安装处理，即 X/Y/Z 原样输出。
 * 如果实测 yaw 随俯仰/横滚变化，或者转向相反，只改这里的符号/交换关系。
 */
#define IST8310_X_SIGN  (1.0f)
#define IST8310_Y_SIGN  (1.0f)
#define IST8310_Z_SIGN  (1.0f)

/* [FIX] 磁力计硬铁偏移，单位 uT。模块装到车身后可后续标定，先默认 0。 */
#define IST8310_X_OFFSET_UT  (0.0f)
#define IST8310_Y_OFFSET_UT  (0.0f)
#define IST8310_Z_OFFSET_UT  (0.0f)

volatile uint8_t ist8310_ready = 0U;
float ac_x, ac_y, ac_z, ac_tmp;

void ist8310_get_angal(void)
{
    (void)ist8310_update(&ac_x, &ac_y, &ac_z, &ac_tmp);
}

uint8_t ist8310_get_data(int16_t *AccX, int16_t *AccY, int16_t *AccZ, int16_t *TEMP)
{
    uint8_t buf[6] = {0};

    if (iic_read_len(IST8310_ADDRESS, 0x03, buf, 6) != 0)
    {
        *AccX = 0;
        *AccY = 0;
        *AccZ = 0;
        *TEMP = 0;
        return 1;
    }

    *AccX = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    *AccY = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    *AccZ = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
    *TEMP = 0;
    return 0;
}

uint8_t ist8310_update(float *ax, float *ay, float *az, float *tmp)
{
    int16_t ax_mg = 0;
    int16_t ay_mg = 0;
    int16_t az_mg = 0;
    int16_t tmp_mg = 0;

    if (ist8310_get_data(&ax_mg, &ay_mg, &az_mg, &tmp_mg) != 0)
    {
        *ax = 0.0f;
        *ay = 0.0f;
        *az = 0.0f;
        *tmp = 0.0f;
        return 1;
    }

    *ax = ((float)ax_mg * MAG_SEN * IST8310_X_SIGN) - IST8310_X_OFFSET_UT;
    *ay = ((float)ay_mg * MAG_SEN * IST8310_Y_SIGN) - IST8310_Y_OFFSET_UT;
    *az = ((float)az_mg * MAG_SEN * IST8310_Z_SIGN) - IST8310_Z_OFFSET_UT;
    *tmp = 0.0f;
    return 0;
}

uint8_t ist8310_init(void)
{
    uint8_t who_am_i;
    uint8_t mode;

    ist8310_ready = 0U;

    /* 软复位后重新配置，避免十轴模块热插拔时保留错误寄存器状态。 */
    iic_write_register(IST8310_ADDRESS, 0x0B, 0x01);
    delay_ms(20);
    iic_write_register(IST8310_ADDRESS, 0x0B, 0x08);
    delay_ms(10);

    who_am_i = iic_read_register(IST8310_ADDRESS, IST8310_WHO_AM_I);
    if (who_am_i != IST8310_WHO_AM_I_VALUE)
    {
        return 1;
    }

    iic_write_register(IST8310_ADDRESS, 0x41, 0x09);
    iic_write_register(IST8310_ADDRESS, 0x42, 0xC0);
    iic_write_register(IST8310_ADDRESS, 0x0A, 0x0B);
    delay_ms(10);

    /* [FIX] 回读输出速率寄存器，确认磁力计真的进入 200Hz 连续输出。 */
    mode = iic_read_register(IST8310_ADDRESS, 0x0A);
    if (mode != 0x0B)
    {
        return 1;
    }

    ist8310_ready = 1U;
    return 0;
}
