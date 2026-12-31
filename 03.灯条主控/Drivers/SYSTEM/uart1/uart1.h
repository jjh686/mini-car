#ifndef __USART_H__
#define __USART_H__

#include "stdio.h"
#include "sys.h"

/* 错误代码 */
#define UART_EOK                     0      /* 没有错误 */
#define UART_ERROR                   1      /* 通用错误 */
#define UART_ETIMEOUT                2      /* 超时错误 */
#define UART_EINVAL                  3      /* 参数错误 */

/* UART收发缓冲大小 */
#define UART1_RX_BUF_SIZE            128
#define UART1_TX_BUF_SIZE            64

/* 裁判系统解析结果 */
extern uint16_t referee_current_hp;     /* 机器人当前剩余血量 */
extern uint16_t referee_max_hp;         /* 机器人最大血量 */
extern uint8_t  referee_online;         /* 1=裁判系统数据有效 0=离线(2s无数据) */

void uart1_init(uint32_t bound);            /* 串口初始化函数 */
void referee_parse_byte(uint8_t b);         /* 裁判系统协议逐字节解析(在中断里调用) */
void referee_check_online(void);            /* 裁判系统在线检测(主循环周期调用) */

#endif

