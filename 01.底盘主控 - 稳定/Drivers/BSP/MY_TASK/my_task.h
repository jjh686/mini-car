#ifndef __MY_TASK_H
#define __MY_TASK_H

#include "sys.h"

/*
 * 这里集中放 FreeRTOS 任务的优先级和栈大小。
 * 数字越大通常越优先；栈大小单位是 Word，不是字节。
 * 【调车参数】修改前应先观察任务运行状态，不要凭感觉同时改很多项。
 */

#define START_TASK_PRIO    10  // 启动任务优先级
#define DATA_GET_PRIO      9   // IMU任务（最高）
#define DATA_COMM_PRIO     8   // NRF任务（次高）
#define OLED_SHOW_PRIO     2   // OLED显示
#define PRINT_PRIO         1   // 打印任务
#define DATA_EXCHANGE_PRIO 7   // 数据交换
#define UART_Trans_PRIO	   6   // 串口传输

/* 堆栈大小定义 */
#define START_STK_SIZE     128
#define DATA_GET_STK_SIZE  256
#define DATA_COMM_SIZE     256
#define OLED_SHOW_STK_SIZE 256
#define PRINT_STK_SIZE     512
#define DATA_EXCHANGE_SIZE 128
#define UART_Trans_SIZE	   256


/* 函数声明 */
void create_task(void);
void start_task(void *pvParameters);
void print_task(void *pvParameters);
void data_get_task(void *pvParameters);
void DATA_COMM_task(void *pvParameters);
void oled_show_task(void *pvParameters);
void data_exchange_task(void *pvParameters);
void UART_Trans_task(void *pvParameters);
void create_task(void);

#endif


