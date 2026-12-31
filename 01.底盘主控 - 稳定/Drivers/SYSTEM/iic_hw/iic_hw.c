#include "iic_hw.h"
#include "delay.h"

/* I2C句柄定义 */
I2C_HandleTypeDef hi2c2;

/* [FIX] I2C 故障锁存：失败后短时间内不再访问总线，避免 1kHz 任务被 HAL 的 BUSY 等待拖死。 */
static volatile uint8_t  s_i2c_fault = 0U;
static volatile uint32_t s_i2c_fault_tick = 0U;

static uint8_t iic_is_fault(void)
{
    if (s_i2c_fault == 0U)
    {
        return 0U;
    }

    if ((HAL_GetTick() - s_i2c_fault_tick) >= IIC_HW_RETRY_MS)
    {
        /* [FIX] 重试前先释放可能被从机拉低的 SDA，避免十轴模块把总线永久锁死。 */
        iic_bus_recover();
        return 0U;
    }

    return 1U;
}

static void iic_set_fault(void)
{
    s_i2c_fault = 1U;
    s_i2c_fault_tick = HAL_GetTick();
}

static void iic_clear_fault(void)
{
    s_i2c_fault = 0U;
}

/**
 * @brief 手动配置GPIO引脚（硬件IIC专用）
 * @note  PB10->I2C2_SCL, PB11->I2C2_SDA
 */
static void IIC_HW_GPIO_Config(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};

    IIC_HW_GPIO_CLK_ENABLE();

    gpio_init_struct.Pin = IIC_HW_SCL_PIN;
    gpio_init_struct.Mode = GPIO_MODE_AF_OD;
    gpio_init_struct.Pull = GPIO_PULLUP;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init_struct.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(IIC_HW_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.Pin = IIC_HW_SDA_PIN;
    gpio_init_struct.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(IIC_HW_GPIO_PORT, &gpio_init_struct);
}

/**
 * @brief 手动配置I2C外设寄存器（HAL库底层）
 */
static void IIC_HW_I2C_Config(void)
{
    IIC_HW_CLK_ENABLE();

    hi2c2.Instance = IIC_HW_I2Cx;
    hi2c2.Init.ClockSpeed = 400000;
    hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1 = 0x00;
    hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2 = 0x00;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    /* [FIX] 初始化失败只置故障标志，不再 while(1) 卡死整机。 */
    if (HAL_I2C_Init(&hi2c2) != HAL_OK)
    {
        iic_set_fault();
    }
}

/**
 * @brief I2C 总线恢复：从设备把 SDA 拉低时，用 9 个 SCL 时钟释放总线。
 */
void iic_bus_recover(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};
    uint8_t i;

    HAL_I2C_DeInit(&hi2c2);

    IIC_HW_GPIO_CLK_ENABLE();
    gpio_init_struct.Pin = IIC_HW_SCL_PIN | IIC_HW_SDA_PIN;
    gpio_init_struct.Mode = GPIO_MODE_OUTPUT_OD;
    gpio_init_struct.Pull = GPIO_PULLUP;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(IIC_HW_GPIO_PORT, &gpio_init_struct);

    HAL_GPIO_WritePin(IIC_HW_GPIO_PORT, IIC_HW_SCL_PIN | IIC_HW_SDA_PIN, GPIO_PIN_SET);
    delay_us(10);

    for (i = 0U; i < 9U; i++)
    {
        HAL_GPIO_WritePin(IIC_HW_GPIO_PORT, IIC_HW_SCL_PIN, GPIO_PIN_RESET);
        delay_us(5);
        HAL_GPIO_WritePin(IIC_HW_GPIO_PORT, IIC_HW_SCL_PIN, GPIO_PIN_SET);
        delay_us(5);
    }

    /* 产生 STOP：SCL 高时 SDA 由低变高 */
    HAL_GPIO_WritePin(IIC_HW_GPIO_PORT, IIC_HW_SDA_PIN, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(IIC_HW_GPIO_PORT, IIC_HW_SCL_PIN, GPIO_PIN_SET);
    delay_us(5);
    HAL_GPIO_WritePin(IIC_HW_GPIO_PORT, IIC_HW_SDA_PIN, GPIO_PIN_SET);
    delay_us(5);

    IIC_HW_GPIO_Config();
    IIC_HW_I2C_Config();
    if (hi2c2.State == HAL_I2C_STATE_READY)
    {
        iic_clear_fault();
    }
    else
    {
        iic_set_fault();
    }
}

/**
 * @brief 硬件IIC初始化（替换原模拟IIC的iic_init函数）
 */
void iic_init(void)
{
    IIC_HW_GPIO_Config();
    IIC_HW_I2C_Config();

    /* [FIX] 上电时如果 BUSY 已经置位，先做一次总线恢复。 */
    if (__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY) != RESET)
    {
        iic_bus_recover();
    }
}

/**
 * @brief 硬件IIC写入单个寄存器（兼容原函数名）
 * @param i2c_addr: I2C设备7位地址（无需左移）
 * @param reg_addr: 寄存器地址
 * @param data: 要写入的数据
 */
void iic_write_register(uint8_t i2c_addr, uint8_t reg_addr, uint8_t data)
{
    /* [FIX] 故障锁存期间直接返回，避免阻塞式 HAL I2C 反复等待。 */
    if (iic_is_fault())
    {
        return;
    }

    /* [FIX] 阻塞式 HAL I2C 不能放在 taskENTER_CRITICAL() 中。 */
    if (HAL_I2C_Mem_Write(&hi2c2,
                          (i2c_addr << 1),
                          reg_addr,
                          I2C_MEMADD_SIZE_8BIT,
                          &data,
                          1,
                          IIC_HW_TIMEOUT) != HAL_OK)
    {
        iic_set_fault();
        return;
    }

    iic_clear_fault();
}

/**
 * @brief 硬件IIC读取单个寄存器（兼容原函数名）
 * @param i2c_addr: I2C设备7位地址
 * @param reg_addr: 寄存器地址
 * @retval 读取到的数据（失败返回0xFF）
 */
uint8_t iic_read_register(uint8_t i2c_addr, uint8_t reg_addr)
{
    uint8_t data = 0xFF;

    if (iic_is_fault())
    {
        return data;
    }

    /* [FIX] 去掉临界区，超时由 HAL 正常返回。 */
    if (HAL_I2C_Mem_Read(&hi2c2,
                         (i2c_addr << 1),
                         reg_addr,
                         I2C_MEMADD_SIZE_8BIT,
                         &data,
                         1,
                         IIC_HW_TIMEOUT) != HAL_OK)
    {
        iic_set_fault();
        return 0xFF;
    }

    iic_clear_fault();
    return data;
}

/**
 * @brief 硬件IIC读取多字节（兼容原函数名）
 * @param i2c_addr: I2C设备7位地址
 * @param reg_addr: 起始寄存器地址
 * @param buf: 数据缓冲区
 * @param len: 读取长度
 * @retval 0:成功, 1:失败（兼容原模拟IIC返回值）
 */
uint8_t iic_read_len(uint8_t i2c_addr, uint8_t reg_addr, uint8_t *buf, uint8_t len)
{
    if (iic_is_fault())
    {
        return 1;
    }

    /* [FIX] 去掉临界区，避免 SysTick 被屏蔽导致 HAL 超时永久不触发。 */
    if (HAL_I2C_Mem_Read(&hi2c2,
                         (i2c_addr << 1),
                         reg_addr,
                         I2C_MEMADD_SIZE_8BIT,
                         buf,
                         len,
                         IIC_HW_TIMEOUT) != HAL_OK)
    {
        iic_set_fault();
        return 1;
    }

    iic_clear_fault();
    return 0;
}

/**
 * @brief I2C错误回调函数（调试用）
 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == IIC_HW_I2Cx)
    {
        iic_set_fault();
    }
}
