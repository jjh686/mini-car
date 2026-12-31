#include "encoder.h"
#include "usart.h"

/**
 * @file 编码器引脚
 * 右编码器: PB6 TIM4_CH1 / PB7 TIM4_CH2, 按键无功能
 * 左编码器: PA6 TIM3_CH1 / PA7 TIM3_CH2, 按键PA4(按下L清零)
 *
 * 左L: 范围-100~100, 开机为0, 正转增大/反转减小, 到±100饱和
 * 右R: 范围0~100环形, 顺时针增大, 逆时针从0回绕到100再减小
 * 两边都是: 旋转ENC_TURNS_FULL圈到达最大值
 */

/* ================== 灵敏度调节(按实际编码器修改) ================== */
#define ENC_COUNTS_PER_DET   4     /* 每格刻度的计数量(四倍频通常为4) */
#define ENC_DET_PER_TURN     15   /* 每圈格数: EC11常见15/20/30, 转一圈看数值变化约33即正确 */
#define ENC_TURNS_FULL       1     /* 转几圈到满量程 */

#define ENC_DET_FULL   (ENC_DET_PER_TURN * ENC_TURNS_FULL)   /* 满量程总格数(默认60格=3圈) */
#define ENC_VAL_DEN    (ENC_DET_FULL - 1)                    /* 映射分母: 让最后一格恰好到100 */
/* ================================================================== */

TIM_HandleTypeDef motor1_encoder = {0};
TIM_HandleTypeDef motor2_encoder = {0};

static int32_t enc_l_res = 0;           /* 左编码器计数残差(<一格) */
static int32_t enc_l_det = 0;           /* 左编码器累计格数 */
static int32_t enc_r_res = 0;           /* 右编码器计数残差 */
static int32_t enc_r_det = 0;           /* 右编码器累计格数 */

/* 左编码器按键(PA4)消抖状态 */
static uint8_t  enc_key_prev = 1;
static uint32_t enc_key_tick = 0;

void encoder_init(void)
{
    TIM_Encoder_InitTypeDef config = {0};
    GPIO_InitTypeDef key_gpio = {0};

    // 电机1编码器（TIM4）配置：范围0-127
    motor1_encoder.Instance = TIM4;
    motor1_encoder.Init.Period = 127;
    motor1_encoder.Init.Prescaler = 0;
    motor1_encoder.Init.CounterMode = TIM_COUNTERMODE_UP;
    motor1_encoder.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

    // 电机2编码器（TIM3）配置：范围0-127
    motor2_encoder.Instance = TIM3;
    motor2_encoder.Init.Period = 127;
    motor2_encoder.Init.Prescaler = 0;
    motor2_encoder.Init.CounterMode = TIM_COUNTERMODE_UP;
    motor2_encoder.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

    // 编码器模式配置（TI1+TI2双沿计数）
    config.EncoderMode = TIM_ENCODERMODE_TI12;
    config.IC1Polarity = TIM_ICPOLARITY_RISING;
    config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC1Prescaler = TIM_ICPSC_DIV1;
    config.IC1Filter = 0xF;

    config.IC2Polarity = TIM_ICPOLARITY_RISING;
    config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC2Prescaler = TIM_ICPSC_DIV1;
    config.IC2Filter = 0xF;

    // 初始化并启动编码器
    HAL_TIM_Encoder_Init(&motor1_encoder, &config);
    HAL_TIM_Encoder_Init(&motor2_encoder, &config);
    HAL_TIM_Encoder_Start(&motor1_encoder, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&motor2_encoder, TIM_CHANNEL_ALL);

    // 左编码器按键PA4: 上拉输入(按下=低)
    __HAL_RCC_GPIOA_CLK_ENABLE();
    key_gpio.Pin = GPIO_PIN_4;
    key_gpio.Mode = GPIO_MODE_INPUT;
    key_gpio.Pull = GPIO_PULLUP;
    key_gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &key_gpio);

    // 按键1(PC13, 正弦变速小陀螺开关): 上拉输入(按下=低)
    // 注意: key_init()在工程中从未被调用, 故此处单独配置PC13
    __HAL_RCC_GPIOC_CLK_ENABLE();
    key_gpio.Pin = GPIO_PIN_13;
    key_gpio.Mode = GPIO_MODE_INPUT;
    key_gpio.Pull = GPIO_PULLUP;
    key_gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &key_gpio);
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM4)
    {
        __HAL_RCC_TIM4_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        GPIO_InitTypeDef gpio_initstruct;
        gpio_initstruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio_initstruct.Mode = GPIO_MODE_INPUT;
        gpio_initstruct.Pull = GPIO_PULLUP;
        gpio_initstruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &gpio_initstruct);
    }
    if(htim->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        GPIO_InitTypeDef gpio_initstruct;
        gpio_initstruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio_initstruct.Mode = GPIO_MODE_INPUT;
        gpio_initstruct.Pull = GPIO_PULLUP;
        gpio_initstruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &gpio_initstruct);
    }
}

/**
 * @brief  右编码器(PB6/PB7 TIM4): 0~100环形计数, ENC_TURNS_FULL圈回绕一圈
 * @note   开机为0, 顺时针增大, 逆时针从0回绕到100再减小
 */
int16_t encoder_r(void)
{
    static uint8_t prev_cnt = 0;
    uint8_t curr_cnt = (uint8_t)__HAL_TIM_GET_COUNTER(&motor1_encoder);
    int16_t diff = (int16_t)curr_cnt - (int16_t)prev_cnt;

    // 修正计数器溢出/下溢导致的差值错误(计数器范围0~127, 模128)
    if (diff > 64) diff -= 128;
    else if (diff < -64) diff += 128;

    // 【方向标定】沿用原标定(取反); 若实测顺时针为减, 注释掉本行
    diff = -diff;

    /* 计数->格数(保留残差, 不丢步) */
    enc_r_res += diff;
    enc_r_det += enc_r_res / ENC_COUNTS_PER_DET;
    enc_r_res %= ENC_COUNTS_PER_DET;
    prev_cnt = curr_cnt;

    /* 格数环形映射0~100: ENC_DET_FULL格(3圈)恰好回绕 */
    int32_t det_mod = ((enc_r_det % ENC_DET_FULL) + ENC_DET_FULL) % ENC_DET_FULL;
    int32_t v = det_mod * 100 / ENC_VAL_DEN;
    return (int16_t)v;
}

/**
 * @brief  左编码器(PA6/PA7 TIM3): -100~100带符号值, ENC_TURNS_FULL圈到满
 * @note   开机为0, 正转增大(正=小陀螺正转), 反转减小, ±100饱和
 */
int16_t encoder_l(void)
{
    static uint8_t prev_cnt = 0;
    uint8_t curr_cnt = (uint8_t)__HAL_TIM_GET_COUNTER(&motor2_encoder);
    int16_t diff = (int16_t)curr_cnt - (int16_t)prev_cnt;

    // 修正计数器溢出/下溢导致的差值错误(计数器范围0~127, 模128)
    if (diff > 64) diff -= 128;
    else if (diff < -64) diff += 128;

    // 【方向标定】沿用原标定(不取反); 若实测正负相反, 打开本行注释
    // diff = -diff;

    /* 计数->格数(保留残差, 不丢步) */
    enc_l_res += diff;
    enc_l_det += enc_l_res / ENC_COUNTS_PER_DET;
    enc_l_res %= ENC_COUNTS_PER_DET;
    prev_cnt = curr_cnt;

    /* 格数映射-100~100, ±100饱和(超过3圈停住, 反转立即回落) */
    int32_t v = enc_l_det * 100 / ENC_VAL_DEN;
    if (v >  100) v =  100;
    if (v < -100) v = -100;
    return (int16_t)v;
}

/**
 * @brief  左编码器按键扫描(PA4, 数据任务每2ms调用)
 * @note   按下(下降沿)且距上次有效按下超过200ms -> L清零
 */
void encoder_key_scan(void)
{
    uint8_t cur = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_RESET) ? 0 : 1;

    if(enc_key_prev == 1 && cur == 0)               /* 按下沿 */
    {
        if(HAL_GetTick() - enc_key_tick > 200)      /* 200ms消抖锁定 */
        {
            enc_key_tick = HAL_GetTick();
            enc_l_res = 0;
            enc_l_det = 0;                          /* 按下左编码器按键: L清零 */
        }
    }
    enc_key_prev = cur;
}

/**
 * @brief  左编码器值清零(也可外部调用)
 */
void encoder_l_reset(void)
{
    enc_l_res = 0;
    enc_l_det = 0;
}
