#include "sys.h"
#include "uart1.h"
#include "string.h"

UART_HandleTypeDef uart1_handle;                                            /* UART1句柄 */

uint8_t uart1_rx_buf[UART1_RX_BUF_SIZE];                                    /* UART1接收缓冲区 */
uint16_t uart1_rx_len = 0;                                                  /* UART1接收字符长度 */

/* ======================= 裁判系统协议解析 =======================
 * 接线: 裁判系统主控 TX -> 本板 PA10(USART1_RX), 共地
 * 波特率: 115200-8-N-1
 * 帧格式: 0xA5 | data_length(2,小端) | seq | CRC8 | data[] | cmd_id(2,小端) | CRC16(2)
 * 血量:   cmd_id = 0x0202, data 前4字节 = 当前血量(2,小端) + 最大血量(2,小端)
 * ================================================================ */
#define REF_DATA_MAX        96      /* 单帧data区最大长度 */
#define REF_HEAD_LEN        5       /* SOF+len+seq+crc8 */
#define REF_TAIL_LEN        4       /* cmd_id(2)+crc16(2) */

uint16_t referee_current_hp = 0;
uint16_t referee_max_hp     = 0;
uint8_t  referee_online     = 0;

static uint32_t referee_last_tick = 0;

static uint8_t  ref_buf[REF_HEAD_LEN + REF_DATA_MAX + REF_TAIL_LEN];
static uint16_t ref_idx = 0;
static uint16_t ref_len = 0;

/**
 * @brief   官方CRC8校验(多项式0x31, 初值0xFF)
 */
static uint8_t referee_crc8(const uint8_t *p, uint16_t len)
{
    uint8_t crc = 0xFF;
    while (len--)
    {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8; i++)
        {
            if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x31);
            else            crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/**
 * @brief   裁判系统协议逐字节解析, 在USART1接收中断中调用
 * @note    完整帧长 = 5(帧头) + data_length + 4(尾部), 收齐一帧校验后提取血量
 */
void referee_parse_byte(uint8_t b)
{
    if (ref_idx == 0)                                   /* 等待帧头 */
    {
        if (b != 0xA5) return;
        ref_buf[ref_idx++] = b;
        return;
    }

    ref_buf[ref_idx++] = b;

    if (ref_idx == 2)                                   /* data_length 低字节 */
    {
        ref_len = b;
    }
    else if (ref_idx == 3)                              /* data_length 高字节 */
    {
        ref_len |= (uint16_t)b << 8;
        if (ref_len == 0 || ref_len > REF_DATA_MAX)     /* 长度非法, 重新同步 */
        {
            ref_idx = 0;
            return;
        }
    }

    if (ref_idx >= ref_len + REF_HEAD_LEN + REF_TAIL_LEN)   /* 整帧收完 */
    {
        if (referee_crc8(ref_buf, 4) == ref_buf[4])         /* 帧头CRC8校验 */
        {
            uint16_t cmd_id = (uint16_t)ref_buf[5 + ref_len] |
                              ((uint16_t)ref_buf[6 + ref_len] << 8);
            if (cmd_id == 0x0202 && ref_len >= 4)           /* 机器人剩余血量 */
            {
                referee_current_hp = (uint16_t)ref_buf[5] | ((uint16_t)ref_buf[6] << 8);
                referee_max_hp     = (uint16_t)ref_buf[7] | ((uint16_t)ref_buf[8] << 8);
                referee_online     = 1;
                referee_last_tick  = HAL_GetTick();
            }
        }
        ref_idx = 0;
    }

    if (ref_idx >= sizeof(ref_buf)) ref_idx = 0;        /* 防溢出保护 */
}

/**
 * @brief   裁判系统在线检测, 主循环中周期调用
 * @note    超过2s没有收到有效数据则判定离线
 */
void referee_check_online(void)
{
    if (referee_online && (HAL_GetTick() - referee_last_tick > 2000))
    {
        referee_online = 0;
    }
}

/**
 * @brief       重定义fputc函数
 * @note        printf函数最终会通过调用fputc输出字符串到串口
 */
int fputc(int ch, FILE *f)
{
    while ((USART1->SR & 0X40) == 0);                                       /* 等待上一个字符发送完成 */

    USART1->DR = (uint8_t)ch;                                               /* 将要发送的字符 ch 写入到DR寄存器 */
    return ch;
}

/**
 * @brief       串口1初始化函数
 * @param       baudrate: 波特率, 根据自己需要设置波特率值
 * @retval      无
 */
void uart1_init(uint32_t baudrate)
{
    /*UART1 初始化设置*/
    uart1_handle.Instance = USART1;                                         /* USART1 */
    uart1_handle.Init.BaudRate = baudrate;                                  /* 波特率 */
    uart1_handle.Init.WordLength = UART_WORDLENGTH_8B;                      /* 字长为8位数据格式 */
    uart1_handle.Init.StopBits = UART_STOPBITS_1;                           /* 一个停止位 */
    uart1_handle.Init.Parity = UART_PARITY_NONE;                            /* 无奇偶校验位 */
    uart1_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;                      /* 无硬件流控 */
    uart1_handle.Init.Mode = UART_MODE_TX_RX;                               /* 收发模式 */
    HAL_UART_Init(&uart1_handle);                                           /* HAL_UART_Init()会使能UART1 */
}

/**
 * @brief       UART底层初始化函数
 * @param       huart: UART句柄类型指针
 * @note        此函数会被HAL_UART_Init()调用
 *              完成时钟使能，引脚配置，中断配置
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio_init_struct;

    if (huart->Instance == USART1)                                          /* 如果是串口1，进行串口1 MSP初始化 */
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();                                       /* 使能串口TX脚时钟 */
        __HAL_RCC_USART1_CLK_ENABLE();                                      /* 使能串口时钟 */

        gpio_init_struct.Pin = GPIO_PIN_9;                                  /* 串口发送引脚号 */
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;                            /* 复用推挽输出 */
        gpio_init_struct.Pull = GPIO_PULLUP;                                /* 上拉 */
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;                      /* IO速度设置为高速 */
        HAL_GPIO_Init(GPIOA, &gpio_init_struct);

        gpio_init_struct.Pin = GPIO_PIN_10;                                 /* 串口RX脚 模式设置 */
        gpio_init_struct.Mode = GPIO_MODE_AF_INPUT;
        HAL_GPIO_Init(GPIOA, &gpio_init_struct);                            /* 串口RX脚 必须设置成输入模式 */

        HAL_NVIC_EnableIRQ(USART1_IRQn);                                    /* 使能USART1中断通道 */
        HAL_NVIC_SetPriority(USART1_IRQn, 3, 3);                            /* 组2，最低优先级:抢占优先级3，子优先级3 */

        __HAL_UART_ENABLE_IT(huart, UART_IT_RXNE);                          /* 使能UART1接收中断 */
        __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);                          /* 使能UART1总线空闲中断 */
    }
}

/**
 * @brief       UART1接收缓冲区清除
 * @param       无
 * @retval      无
 */
void uart1_rx_clear(void)
{
    memset(uart1_rx_buf, 0, sizeof(uart1_rx_buf));                          /* 清空接收缓冲区 */
    uart1_rx_len = 0;                                                       /* 接收计数器清零 */
}

/**
 * @brief       串口1中断服务函数
 * @note        RXNE中断 -> 逐字节送入裁判系统协议解析器
 *              (PA9 仍为printf调试发送, 裁判系统TX接PA10)
 */
void USART1_IRQHandler(void)
{
    uint8_t receive_data = 0;
    if(__HAL_UART_GET_FLAG(&uart1_handle, UART_FLAG_RXNE) != RESET)         /* 接收到一个字节 */
    {
        HAL_UART_Receive(&uart1_handle, &receive_data, 1, 1000);
        referee_parse_byte(receive_data);                                   /* 送入协议解析器 */
    }

    if (__HAL_UART_GET_FLAG(&uart1_handle, UART_FLAG_IDLE) != RESET)        /* 总线空闲中断, 仅清标志 */
    {
        __HAL_UART_CLEAR_IDLEFLAG(&uart1_handle);
    }
}
