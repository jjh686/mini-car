#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "my_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "data.h"
#include "adc.h"
#include "encoder.h"
#include "oled.h"
#include "key.h"
#include "nrf24L01.h"
#include <string.h>

TaskHandle_t StartTask_Handler;
TaskHandle_t DATA_GET_Task_Handler;
TaskHandle_t DATA_SEND_Handler;
TaskHandle_t OLED_SHOW_Task_Handler;
TaskHandle_t printTask_Handler;
TaskHandle_t HP_RX_Task_Handler;

void create_task(void)
{
    xTaskCreate((TaskFunction_t )start_task,            /* 任务函数 */
                (const char*    )"start_task",          /* 任务名称 */
                (uint16_t       )START_STK_SIZE,        /* 任务堆栈大小 */
                (void*          )NULL,                  /* 传入给任务函数的参数 */
                (UBaseType_t    )START_TASK_PRIO,       /* 任务优先级 */
                (TaskHandle_t*  )&StartTask_Handler);   /* 任务句柄 */
}
/**
 * @brief   start_task
 * @param   pvParameters: 传入参数(未用到)
 * @retval  无
 */
void start_task(void *pvParameters)
{
    taskENTER_CRITICAL();           /* 进入临界区 */
	
    /* 创建data_print任务 */
    xTaskCreate((TaskFunction_t )print_task,
                (const char*    )"print_task",
                (uint16_t       )print_STK_SIZE,
                (void*          )NULL,
                (UBaseType_t    )print_PRIO,
                (TaskHandle_t*  )&printTask_Handler);
				
    /* 创建data_get任务 */
    xTaskCreate((TaskFunction_t )data_get_task,
                (const char*    )"data_get_task",
                (uint16_t       )DATA_GET_STK_SIZE,
                (void*          )NULL,
                (UBaseType_t    )DATA_GET_PRIO,
                (TaskHandle_t*  )&DATA_GET_Task_Handler);
                
    /* 创建DATA_SEND任务 */
    xTaskCreate((TaskFunction_t )DATA_SEND_task,
                (const char*    )"DATA_SEND_task",
                (uint16_t       )DATA_SEND_SIZE,
                (void*          )NULL,
                (UBaseType_t    )DATA_SEND,
                (TaskHandle_t*  )&DATA_SEND_Handler);
 
    /* 创建oled_show任务 */
    xTaskCreate((TaskFunction_t )oled_show_task,
                (const char*    )"oled_show_task",
                (uint16_t       )OLED_SHOW_STK_SIZE,
                (void*          )NULL,
                (UBaseType_t    )OLED_SHOW_PRIO,
                (TaskHandle_t*  )&OLED_SHOW_Task_Handler);

    /* 血量/受击同步接收已合并进 DATA_SEND_task(单任务独占SPI2, 零竞态且精准同步) */

    vTaskDelete(StartTask_Handler); /* 删除开始任务 */
    taskEXIT_CRITICAL();            /* 退出临界区 */
}
/**
 * @brief   打印任务
 * @param   pvParameters: 传入参数(未用到)
 * @retval  无
 */
void print_task(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
		data_print();
        vTaskDelay(10);
    }
}
/**
 * @brief   data_get任务
 * @param   pvParameters: 传入参数(未用到)
 * @retval  无
 */
void data_get_task(void *pvParameters)
{
    while(1)
    {
		data_change();
		vTaskDelay(2);
    }
}

/**
 * @brief   DATA_SEND任务(含同步血量/受击回传接收窗口)
 * @note    每5帧(~50ms)在遥控帧[22..23]附加同步邀约(seq + 0xA6),
 *          发完后立刻切到频道50开最长14ms窗口等待灯条回传, 收到即刻退出恢复遥控发送
 */
void DATA_SEND_task(void *pvParameters)
{
    static uint8_t tx_frame[32];
    static uint8_t hp_rx[32] = {0};
    uint8_t frame_div = 0;
    uint8_t sync_seq = 0;

    while(1)
    {
        memcpy(tx_frame, Send_Out, sizeof(tx_frame));

        if(++frame_div >= 5)
        {
            frame_div = 0;
            if(++sync_seq == 0) sync_seq = 1;
            tx_frame[22] = sync_seq;                /* 同步回传序号(非0) */
            tx_frame[23] = 0xA6;                    /* 同步邀约标志 */

            NRF24L01_TxPacket(tx_frame);            /* 频道30发出带同步标志的遥控帧 */

            /* 立刻切到频道50等待灯条主控同步回传血量/受击次数 */
            nrf_rx_window = 1;
            A_nrf24l01_rx_from_B_fast();

            {
                uint32_t win_start = HAL_GetTick();
                while((HAL_GetTick() - win_start) < 14U)
                {
                    if(NRF24L01_RxPacket(hp_rx) == 0)
                    {
                        if(hp_rx[0] == 0xAA && hp_rx[19] == 0xFF)
                        {
                            armor_hp         = ((uint16_t)hp_rx[1] << 8) | hp_rx[2];
                            armor_hp_max     = ((uint16_t)hp_rx[3] << 8) | hp_rx[4];
                            armor_color_mode = hp_rx[5];
                            armor_hit_cnt    = ((uint16_t)hp_rx[6] << 8) | hp_rx[7];
                            armor_hp_online  = 1;
                            break;                  /* 收到立刻退出, 典型窗口仅3~5ms */
                        }
                    }
                    vTaskDelay(1);
                }
            }

            A_nrf24l01_tx_to_B_fast();              /* 切回频道30遥控发送 */
            nrf_rx_window = 0;
            vTaskDelay(5);                          /* 保持整体接近10ms遥控节奏 */
        }
        else
        {
            tx_frame[22] = 0;
            tx_frame[23] = 0;
            NRF24L01_TxPacket(tx_frame);
            vTaskDelay(10);
        }
    }
}

/**
 * @brief   HP_RX任务(已合并到DATA_SEND_task, 保留空实现兼容头文件声明)
 */
void HP_RX_task(void *pvParameters)
{
    vTaskDelete(NULL);
}

void oled_show_task(void *pvParameters)
{
	uint8_t  first_draw = 1;
	uint8_t  prev_key = 0;
	uint8_t  prev_dead = 0;
	uint8_t  prev_online = 0;
	uint16_t prev_hp = 0;
	uint8_t  prev_mode = 0;
	uint16_t prev_hit = 0;
	uint8_t  prev_k5 = 0;
	int16_t  prev_l = 0;
	int16_t  prev_r = 0;

	oled_fill(0x00);
    while(1)
    {
		uint8_t  cur_key    = key_num;
		uint8_t  cur_dead   = armor_dead;
		uint8_t  cur_online = armor_hp_online;
		uint16_t cur_hp     = armor_hp;
		uint8_t  cur_mode   = armor_color_mode;
		uint16_t cur_hit    = armor_hit_cnt;
		uint8_t  cur_k5     = key5_cnt;
		int16_t  cur_l      = encoder_value[0];
		int16_t  cur_r      = encoder_value[1];

		/* 第1行: 按键状态 + OPEN/LOCK (按需局部刷新, 收到新数据20ms内上屏) */
		if(first_draw || cur_key != prev_key){
			prev_key = cur_key;
			snprintf(key_num_buffer, sizeof(key_num_buffer),"key:%02X",cur_key);
			oled_show_string(0, 0,key_num_buffer,12);
		}

		if(first_draw || cur_dead != prev_dead){
			prev_dead = cur_dead;
			oled_show_string(92, 0, cur_dead ? "LOCK" : "OPEN", 12);
		}

		/* 第2行: 装甲板当前血量(0~10000) + 颜色模式号(1~5) */
		if(first_draw || cur_online != prev_online || cur_hp != prev_hp){
			prev_hp = cur_hp;
			if(cur_online){
				snprintf(hp_buffer, sizeof(hp_buffer),"HP:%5u ",cur_hp);
			}else{
				snprintf(hp_buffer, sizeof(hp_buffer),"HP:----- ");
			}
			oled_show_string(0, 2, hp_buffer, 12);
		}

		if(first_draw || cur_online != prev_online || cur_mode != prev_mode){
			prev_mode = cur_mode;
			if(cur_online){
				snprintf(hp_buffer, sizeof(hp_buffer),"MODE:%u ",cur_mode);
			}else{
				snprintf(hp_buffer, sizeof(hp_buffer),"MODE:- ");
			}
			oled_show_string(64, 2, hp_buffer, 12);
		}

		/* 第3行: 装甲板被击打次数 + 本地key5计数 */
		if(first_draw || cur_online != prev_online || cur_hit != prev_hit){
			prev_hit = cur_hit;
			if(cur_online){
				snprintf(hp_buffer, sizeof(hp_buffer),"HIT:%5u",cur_hit);
			}else{
				snprintf(hp_buffer, sizeof(hp_buffer),"HIT:-----");
			}
			oled_show_string(0, 4, hp_buffer, 12);
		}

		if(first_draw || cur_k5 != prev_k5){
			prev_k5 = cur_k5;
			snprintf(hp_buffer, sizeof(hp_buffer),"K5:%3u ",cur_k5);
			oled_show_string(64, 4, hp_buffer, 12);
		}

		/* 第4行: 左右编码器值 */
		if(first_draw || cur_l != prev_l){
			prev_l = cur_l;
			snprintf(hp_buffer, sizeof(hp_buffer),"L:%5d",cur_l);
			oled_show_string(0, 6, hp_buffer, 12);
		}

		if(first_draw || cur_r != prev_r){
			prev_r = cur_r;
			snprintf(hp_buffer, sizeof(hp_buffer),"R:%5d",cur_r);
			oled_show_string(64, 6, hp_buffer, 12);
		}

		prev_online = cur_online;
		first_draw = 0;

		vTaskDelay(20);
    }
}

