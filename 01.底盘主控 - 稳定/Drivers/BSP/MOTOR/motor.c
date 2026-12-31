#include "motor.h"

/*
 * 【电机输出链】运动学命令 -> MOTOR_PWM_UPDATE() -> 编码器速度闭环 -> motorX_move() -> TIM8 PWM。
 * 正负号决定方向，绝对值决定 PWM 大小。架空逐轮测试后再检查运动学正负号。
 * 【调车参数】MOTOR_PWM_LIMIT、SPEED_BALANCE_KP、SPEED_BALANCE_KI、SPEED_TRIM_LIMIT。
 */
#include "stdlib.h"
/* 电机与引脚对应关系：MOTOR1～MOTOR4 分别使用各自的方向引脚和 TIM8 PWM 通道。 */

#define MOTOR_GPIO1_PORT GPIOE
#define MOTOR_GPIO2_PORT GPIOB

#define MOTOR1_GPIO_P1 GPIO_PIN_8
#define MOTOR1_GPIO_P2 GPIO_PIN_9

#define MOTOR2_GPIO_P1 GPIO_PIN_0
#define MOTOR2_GPIO_P2 GPIO_PIN_1

#define MOTOR3_GPIO_P1 GPIO_PIN_12
#define MOTOR3_GPIO_P2 GPIO_PIN_13

#define MOTOR4_GPIO_P1 GPIO_PIN_14
#define MOTOR4_GPIO_P2 GPIO_PIN_15

TIM_HandleTypeDef pwm_handle = {0};

/*
 * 电机控制的调试参数集中在这里：
 * - MOTOR_PWM_LIMIT：PWM 最大量程；
 * - SPEED_BALANCE_KP / KI：速度平衡控制增益；
 * - SPEED_TRIM_LIMIT：积分/修正的最大限幅；
 *
 * 调车时最容易出问题的地方通常不是电机方向，而是这几个参数。
 * 若车“跑起来但抖”或者“某一侧偏快”，优先检查这里。
 */
/* 四路正交编码器：软件电机 1～4 依次对应 TIM4、TIM2、TIM3、TIM1。 */
#define MOTOR_PWM_LIMIT             16799//PWM 最大量程
#define SPEED_BALANCE_KP            60//速度平衡控制增益
#define SPEED_BALANCE_KI            4//速度平衡控制增益
#define SPEED_TRIM_LIMIT            3000//积分/修正的最大限幅

static TIM_HandleTypeDef encoder_handle[4];
static uint32_t encoder_speed_q8[4] = {0};
static int32_t speed_integral[4] = {0};
static int32_t previous_target[4] = {0};

volatile int32_t motor_target_pwm[4] = {0};
volatile int16_t motor_encoder_delta[4] = {0};
volatile int16_t motor_speed_feedback[4] = {0};			// 电机速度反馈值，由编码器计数计算得到。

// 初始化电机方向控制 GPIO。
/* motor_init：初始化方向 GPIO 和编码器；PWM 定时器另由 pwm_init 配置。 */
void motor_init(void)
{
		GPIO_InitTypeDef gpio_initstruct;
	
		__HAL_RCC_GPIOE_CLK_ENABLE();
		gpio_initstruct.Pin = MOTOR3_GPIO_P1|MOTOR3_GPIO_P2|MOTOR2_GPIO_P1|MOTOR2_GPIO_P2|MOTOR4_GPIO_P1|MOTOR4_GPIO_P2;
		gpio_initstruct.Mode = GPIO_MODE_OUTPUT_PP;
		gpio_initstruct.Pull = GPIO_PULLUP;
		gpio_initstruct.Speed = GPIO_SPEED_FREQ_HIGH;
		HAL_GPIO_Init(MOTOR_GPIO1_PORT,&gpio_initstruct);
	
		__HAL_RCC_GPIOB_CLK_ENABLE();
		gpio_initstruct.Pin = MOTOR1_GPIO_P1|MOTOR1_GPIO_P2;
		gpio_initstruct.Mode = GPIO_MODE_OUTPUT_PP;
		gpio_initstruct.Pull = GPIO_PULLUP;
		gpio_initstruct.Speed = GPIO_SPEED_FREQ_HIGH;
		HAL_GPIO_Init(MOTOR_GPIO2_PORT,&gpio_initstruct);

	encoder_init();
}

/* pwm_init：配置 TIM8 四路 PWM；arr/psc 会影响频率和比较值上限。 */
void pwm_init(uint16_t arr,uint16_t psc)
{
		TIM_OC_InitTypeDef pwm_config = {0};
	
		pwm_handle.Instance = TIM8;					// 指定使用 TIM8 产生 PWM。
		pwm_handle.Init.Prescaler = psc;
		pwm_handle.Init.Period = arr;
		pwm_handle.Init.CounterMode = TIM_COUNTERMODE_UP;// 设置 PWM 计数周期上限。
		
		HAL_TIM_PWM_Init(&pwm_handle);
		
		pwm_config.OCMode = TIM_OCMODE_PWM1; // 配置定时器为通用 PWM 输出模式。
		pwm_config.Pulse  = 0;
		pwm_config.OCPolarity = TIM_OCPOLARITY_HIGH;// PWM 初始比较值为 0，电机初始不输出。
		
		HAL_TIM_PWM_ConfigChannel(&pwm_handle,&pwm_config,TIM_CHANNEL_1);
		HAL_TIM_PWM_ConfigChannel(&pwm_handle,&pwm_config,TIM_CHANNEL_2);
		HAL_TIM_PWM_ConfigChannel(&pwm_handle,&pwm_config,TIM_CHANNEL_3);
		HAL_TIM_PWM_ConfigChannel(&pwm_handle,&pwm_config,TIM_CHANNEL_4);
		
		HAL_TIM_PWM_Start(&pwm_handle,TIM_CHANNEL_1); 
		HAL_TIM_PWM_Start(&pwm_handle,TIM_CHANNEL_2); 
		HAL_TIM_PWM_Start(&pwm_handle,TIM_CHANNEL_3); 
		HAL_TIM_PWM_Start(&pwm_handle,TIM_CHANNEL_4); 
		
}
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM8){
        GPIO_InitTypeDef gpio_initstruct;

        __HAL_RCC_TIM8_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();

        gpio_initstruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
        gpio_initstruct.Mode = GPIO_MODE_AF_PP;
        gpio_initstruct.Pull = GPIO_PULLUP;
        gpio_initstruct.Speed = GPIO_SPEED_FREQ_HIGH;
        gpio_initstruct.Alternate = GPIO_AF3_TIM8; // 将 PC6～PC9 设置为 TIM8 的复用功能。

        HAL_GPIO_Init(GPIOC, &gpio_initstruct);
    }
}

void motor1(int i)
{
	if(i == 1){
		HAL_GPIO_WritePin(MOTOR_GPIO2_PORT,MOTOR1_GPIO_P1,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(MOTOR_GPIO2_PORT,MOTOR1_GPIO_P2,GPIO_PIN_SET);
	}	
	if(i == 0){
		HAL_GPIO_WritePin(MOTOR_GPIO2_PORT,MOTOR1_GPIO_P1,GPIO_PIN_SET);
		HAL_GPIO_WritePin(MOTOR_GPIO2_PORT,MOTOR1_GPIO_P2,GPIO_PIN_RESET);	
	}
}
void motor2(int i)
{
	if(i == 1){
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR2_GPIO_P1,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR2_GPIO_P2,GPIO_PIN_SET);
	}	
	if(i == 0){
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR2_GPIO_P1,GPIO_PIN_SET);
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR2_GPIO_P2,GPIO_PIN_RESET);	
	}
}
void motor3(int i)
{
	if(i == 1){
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR3_GPIO_P1,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR3_GPIO_P2,GPIO_PIN_SET);
	}	
	if(i == 0){
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR3_GPIO_P1,GPIO_PIN_SET);
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR3_GPIO_P2,GPIO_PIN_RESET);	
	}
}
void motor4(int i)
{
	if(i == 1){
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR4_GPIO_P1,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR4_GPIO_P2,GPIO_PIN_SET);
	}	
	if(i == 0){
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR4_GPIO_P1,GPIO_PIN_SET);
		HAL_GPIO_WritePin(MOTOR_GPIO1_PORT,MOTOR4_GPIO_P2,GPIO_PIN_RESET);	
	}
}


void motor1_speed(uint16_t val)//占空比(转速) = 比较值(val) ÷ (ARR(16799) + 1)
{
			__HAL_TIM_SET_COMPARE(&pwm_handle,TIM_CHANNEL_4,val);
}
void motor2_speed(uint16_t val)
{
			__HAL_TIM_SET_COMPARE(&pwm_handle,TIM_CHANNEL_3,val);
}
void motor3_speed(uint16_t val)
{
			__HAL_TIM_SET_COMPARE(&pwm_handle,TIM_CHANNEL_2,val);
}
void motor4_speed(uint16_t val)
{
			__HAL_TIM_SET_COMPARE(&pwm_handle,TIM_CHANNEL_1,val);
}


/* motor1_move：val 正负选方向，abs(val) 作为 PWM 大小。 */
void motor1_move(int val)
{
		if(val>0){motor1(1);}
		if(val<0){motor1(0);}
		motor1_speed(abs(val));
}
void motor2_move(int val)
{
		if(val>0){motor2(1);}
		if(val<0){motor2(0);}
		motor2_speed(abs(val));
}
void motor3_move(int val)
{
		if(val>0){motor3(1);}
		if(val<0){motor3(0);}
		motor3_speed(abs(val));
}
void motor4_move(int val)
{
		if(val>0){motor4(1);}
		if(val<0){motor4(0);}
		motor4_speed(abs(val));
}

void MOTOR_PWM_UPDATE(int val1,int val2,int val3,int val4)
{
    int32_t target[4];
    uint8_t i;

    target[0] = val1;
    target[1] = val2;
    target[2] = val3;
    target[3] = val4;

    /* 先保存运动学给出的基础 PWM，随后由编码器反馈进行修正。 */
    for (i = 0; i < 4; i++)
    {
        if (target[i] > MOTOR_PWM_LIMIT) target[i] = MOTOR_PWM_LIMIT;
        if (target[i] < -MOTOR_PWM_LIMIT) target[i] = -MOTOR_PWM_LIMIT;
        motor_target_pwm[i] = target[i];
    }
}

static void encoder_timer_init(TIM_HandleTypeDef *handle, TIM_TypeDef *instance)
{
    TIM_Encoder_InitTypeDef config = {0};

    handle->Instance = instance;
    handle->Init.Prescaler = 0;
    handle->Init.CounterMode = TIM_COUNTERMODE_UP;
    handle->Init.Period = 0xFFFF;
    handle->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    handle->Init.RepetitionCounter = 0;

    config.EncoderMode = TIM_ENCODERMODE_TI12;
    config.IC1Polarity = TIM_ICPOLARITY_RISING;
    config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC1Prescaler = TIM_ICPSC_DIV1;
    config.IC1Filter = 8;
    config.IC2Polarity = TIM_ICPOLARITY_RISING;
    config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC2Prescaler = TIM_ICPSC_DIV1;
    config.IC2Filter = 8;

    HAL_TIM_Encoder_Init(handle, &config);
    __HAL_TIM_SET_COUNTER(handle, 0);
    HAL_TIM_Encoder_Start(handle, TIM_CHANNEL_ALL);
}

void encoder_init(void)
{
    /* 软件电机编号与板上接口映射：1=MOTOR3，2=MOTOR4，3=MOTOR1，4=MOTOR2。 */
    encoder_timer_init(&encoder_handle[0], TIM4); /* PB6/PB7 */
    encoder_timer_init(&encoder_handle[1], TIM2); /* PA0/PA1 */
    encoder_timer_init(&encoder_handle[2], TIM3); /* PA6/PA7 */
    encoder_timer_init(&encoder_handle[3], TIM1); /* PA8/PA9 */
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    if (htim->Instance == TIM1)
    {
        __HAL_RCC_TIM1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
        gpio.Alternate = GPIO_AF1_TIM1;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
    else if (htim->Instance == TIM2)
    {
        __HAL_RCC_TIM2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
        gpio.Alternate = GPIO_AF1_TIM2;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
    else if (htim->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
    else if (htim->Instance == TIM4)
    {
        __HAL_RCC_TIM4_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Alternate = GPIO_AF2_TIM4;
        HAL_GPIO_Init(GPIOB, &gpio);
    }
}

static int32_t clamp_trim(int32_t value)
{
    if (value > SPEED_TRIM_LIMIT) return SPEED_TRIM_LIMIT;
    if (value < -SPEED_TRIM_LIMIT) return -SPEED_TRIM_LIMIT;
    return value;
}

void motor_speed_control_update(void)
{
    /*
     * 这是速度闭环控制核心：
     * 1. 读取编码器变化量，计算各电机速度反馈；
     * 2. 对比目标速度和实际反馈速度；
     * 3. 使用比例 + 积分修正来微调 PWM 输出；
     *
     * 这里的代码是为了让四个电机的速度尽量一致，避免一侧快一侧慢。
     * 若车在原地打转时偏斜，优先检查这一段。
     */
    int32_t target[4];
    int32_t target_abs[4];
    int32_t feedback[4];
    int32_t target_sum = 0;
    int32_t feedback_sum = 0;
    int32_t pwm_limit = (int32_t)pwm_handle.Init.Period;
    uint8_t i;

    if (pwm_limit <= 0) pwm_limit = MOTOR_PWM_LIMIT;

    /* 依次读取并清零四路计数器；在约 10 ms 周期内可按有符号变化量处理。 */
    for (i = 0; i < 4; i++)
    {
        int32_t delta = (int16_t)__HAL_TIM_GET_COUNTER(&encoder_handle[i]);
        int32_t magnitude;

        __HAL_TIM_SET_COUNTER(&encoder_handle[i], 0);
        motor_encoder_delta[i] = (int16_t)delta;
        magnitude = (delta < 0) ? -delta : delta;

        encoder_speed_q8[i] = (encoder_speed_q8[i] * 3U + ((uint32_t)magnitude << 8)) / 4U;
        feedback[i] = (int32_t)((encoder_speed_q8[i] + 128U) >> 8);
        if (feedback[i] > 32767) feedback[i] = 32767;
        motor_speed_feedback[i] = (int16_t)feedback[i];

        target[i] = motor_target_pwm[i];
        target_abs[i] = (target[i] < 0) ? -target[i] : target[i];
        if (target_abs[i] > 0)
        {
            target_sum += target_abs[i];
            feedback_sum += feedback[i];
        }
    }

    for (i = 0; i < 4; i++)
    {
        int32_t command;
        int32_t error = 0;
        int32_t trim;

        if (target_abs[i] == 0)
        {
            speed_integral[i] = 0;
            previous_target[i] = 0;
            command = 0;
        }
        else
        {
            if ((previous_target[i] > 0 && target[i] < 0) ||
                (previous_target[i] < 0 && target[i] > 0))
            {
                speed_integral[i] = 0;
            }
            previous_target[i] = target[i];

            if (feedback_sum > 0 && target_sum > 0)
            {
                int32_t expected = (int32_t)(((int64_t)feedback_sum * target_abs[i] +
                                               target_sum / 2) / target_sum);
                error = expected - feedback[i];
                speed_integral[i] = clamp_trim(speed_integral[i] + SPEED_BALANCE_KI * error);
            }
            else
            {
                /* 编码器未连接或轮子未转动时，逐渐减小积分并保留原来的开环输出。 */
                speed_integral[i] = speed_integral[i] * 3 / 4;
            }

            trim = clamp_trim(SPEED_BALANCE_KP * error + speed_integral[i]);
            command = target_abs[i] + trim;
            if (command < 0) command = 0;
            if (command > pwm_limit) command = pwm_limit;
            if (target[i] < 0) command = -command;
        }

        if (i == 0) motor1_move(command);
        else if (i == 1) motor2_move(command);
        else if (i == 2) motor3_move(command);
        else motor4_move(command);
    }
}
