#include "imu.h"
#include "math.h"
#include "MahonyAHRS.h"
#include "bmi088.h"
#include "bmi055.h"
#include "ist8310.h"
#include "usart.h"
#include "data.h"

/*
 * [FIX] 十轴姿态链路：
 * BMI055 加速度+角速度 + IST8310 磁力计 -> Mahony -> yaw/pitch/roll。
 * 磁力计未接入或掉线时自动退回六轴，不影响底盘运行。
 */
#define IMU_MAG_SETTLE_SAMPLES        2000U
#define IMU_MAG_LOST_SAMPLES          2000U
#define IMU_IMU_ONLY_SETTLE_SAMPLES   20U
#define IMU_MAG_MIN_NORM_SQ           1.0f

volatile uint8_t imu_data_valid = 0U;
volatile uint8_t imu_mag_valid = 0U;

static uint16_t yaw_settle_count = 0U;
static uint16_t mag_lost_count = 0U;
static uint8_t  mag_expected = 0U;
static uint8_t  use_bmi088 = 0U;
static uint8_t  yaw_zero_ready = 0U;
static float    yaw_zero = 0.0f;

void imu_init(void)
{
    imu_data_valid = 0U;
    imu_mag_valid = 0U;

    yaw_settle_count = 0U;
    mag_lost_count = 0U;
    yaw_zero_ready = 0U;
    yaw_zero = 0.0f;
    use_bmi088 = bmi088_ready;
    mag_expected = ist8310_ready;

    AHRS_init(INS_quat, gyro, mag);
}

void imu_updata(void)
{
    float gyro_rad[3];
    float mag_norm_sq;
    uint8_t use_mag = 0U;

    imu_data_valid = 0U;
    imu_mag_valid = 0U;

    if (use_bmi088 != 0U)
    {
        if (BMI088_update(&accel[0], &accel[1], &accel[2],
                          &gyro[0], &gyro[1], &gyro[2], &temp[0]) != 0U)
        {
            return;
        }
    }
    else
    {
        if (bmi055_ready == 0U)
        {
            return;
        }
        if (BMI055_update(&accel[0], &accel[1], &accel[2],
                          &gyro[0], &gyro[1], &gyro[2], &temp[0]) != 0U)
        {
            return;
        }
    }

    if (mag_expected != 0U)
    {
        if (ist8310_update(&mag[0], &mag[1], &mag[2], &temp[1]) == 0U)
        {
            mag_norm_sq = mag[0] * mag[0] + mag[1] * mag[1] + mag[2] * mag[2];
            if (mag_norm_sq > IMU_MAG_MIN_NORM_SQ)
            {
                use_mag = 1U;
                mag_lost_count = 0U;
            }
        }

        if (use_mag == 0U)
        {
            mag[0] = 0.0f;
            mag[1] = 0.0f;
            mag[2] = 0.0f;
            if (mag_lost_count < IMU_MAG_LOST_SAMPLES)
            {
                mag_lost_count++;
            }
            else
            {
                /* 磁力计长时间掉线后不再尝试融合，避免恢复瞬间 yaw 跳变。 */
                mag_expected = 0U;
            }
        }
    }
    else
    {
        mag[0] = 0.0f;
        mag[1] = 0.0f;
        mag[2] = 0.0f;
    }

    imu_mag_valid = use_mag;

    if (use_bmi088 != 0U)
    {
        /* BMI088 驱动已换算为 rad/s。 */
        gyro_rad[0] = gyro[0];
        gyro_rad[1] = gyro[1];
        gyro_rad[2] = gyro[2];
    }
    else
    {
        /* BMI055 驱动输出 deg/s，Mahony 需要 rad/s。 */
        gyro_rad[0] = gyro[0] * (PI / 180.0f);
        gyro_rad[1] = gyro[1] * (PI / 180.0f);
        gyro_rad[2] = gyro[2] * (PI / 180.0f);
    }

    AHRS_update(INS_quat, 0.001f, gyro_rad, accel, mag);
    get_angle(INS_quat, &INS_angle[0], &INS_angle[1], &INS_angle[2]);

    /*
     * [FIX] 磁力计解算的是“相对地磁北”的绝对航向；yaw PID 需要的是上电时
     * 的相对零位。等姿态收敛后记录一次基准，避免上电后底盘自行旋转。
     */
    if (yaw_zero_ready == 0U)
    {
        if ((use_mag != 0U) && (yaw_settle_count < IMU_MAG_SETTLE_SAMPLES))
        {
            yaw_settle_count++;
            return;
        }
        else if (use_mag != 0U)
        {
            yaw_zero = INS_angle[0];
            yaw_zero_ready = 1U;
        }
        else if ((mag_expected == 0U) && (yaw_settle_count < IMU_IMU_ONLY_SETTLE_SAMPLES))
        {
            yaw_settle_count++;
            return;
        }
        else if (mag_expected == 0U)
        {
            yaw_zero = 0.0f;
            yaw_zero_ready = 1U;
        }
        else
        {
            return;
        }
    }

    INS_angle[0] = normalizeAngleRad(INS_angle[0] - yaw_zero);

    INS_continuous_angle[0] = process_continuous_angle(0, INS_angle[0]);
    INS_continuous_angle[1] = process_continuous_angle(1, INS_angle[1]);
    INS_continuous_angle[2] = process_continuous_angle(2, INS_angle[2]);

    INS_angle_filtered[0] = low_pass_filter(INS_continuous_angle[0], &angle_lpf[0]);
    INS_angle_filtered[1] = low_pass_filter(INS_continuous_angle[1], &angle_lpf[1]);
    INS_angle_filtered[2] = low_pass_filter(INS_continuous_angle[2], &angle_lpf[2]);

    imu_data_valid = 1U;
}

void AHRS_init(float quat[4], float accel[3], float mag[3])
{
    (void)accel;
    (void)mag;

    quat[0] = 1.0f;
    quat[1] = 0.0f;
    quat[2] = 0.0f;
    quat[3] = 0.0f;
}

void AHRS_update(float quat[4], float time, float gyro[3], float accel[3], float mag[3])
{
    (void)time;

    /* 磁力计无效时 mag 已清零，Mahony 会自动退回六轴算法。 */
    MahonyAHRSupdate(quat, gyro[0], gyro[1], gyro[2],
                     accel[0], accel[1], accel[2],
                     mag[0], mag[1], mag[2]);
}

void get_angle(float q[4], float *yaw, float *pitch, float *roll)
{
    *yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                  2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f);
    *pitch = asinf(-2.0f * (q[1] * q[3] - q[0] * q[2]));
    *roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                   2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f);
}
