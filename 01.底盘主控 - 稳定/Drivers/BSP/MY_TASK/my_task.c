#include "my_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "string.h"
#include "stdio.h"

/* ����ҵ��ģ�������ͷ�ļ��� */
#include "imu.h"
#include "nrf24L01.h"
#include "oled.h"
#include "led.h"
#include "data.h"
#include "usart.h"
#include "motor.h"

/*
 * ������������data_get_task Լ 1 ms ���� IMU/PID��DATA_COMM_task Լ 2 ms ���� NRF��
 * data_exchange_task Լ 1 ms �������ݺͼ�����Ŀ�꣬��Լ 10 ms ��һ���ٶȱջ���
 * UART_Trans_task ��ǰԼ 5 ms ����״̬֡�����ڡ����ȼ���ջ��С���ǡ�������������
 */

/* ��������ľ�������ڱ�ʶ�͹������� */
TaskHandle_t StartTask_Handler;
TaskHandle_t DATA_GET_Task_Handler;
TaskHandle_t DATA_COMM_Handler;
TaskHandle_t OLED_SHOW_Task_Handler;
TaskHandle_t PRINT_Task_Handler;
TaskHandle_t DATA_Exchange_Handler;
TaskHandle_t UART_Trans_Handler;

/*
 * ���񴴽���ڣ�
 * ����ֻ������һ��������ȼ��� start_task��������ҵ���������������ٴ�����
 * �������ĺô���ϵͳ����ʱ������������ĳ�ʼ�����ٽ����������ģ�顣
 *
 * ����ʱ���ĳ�����񲻹��������ȿ���
 * 1. �����Ƿ񱻴�����
 * 2. ���ȼ��Ƿ���ʣ�
 * 3. �Ƿ� vTaskDelete(NULL) ɾ����
 * 4. �Ƿ���ѭ���а��̶��������С�
 */
/*
 * create_task��������һ������
 * �������壺���������������ơ�ջ��С��������������ȼ�����������ַ��
 * ����ֻ���� start_task��start_task �ٴ���������ҵ������
 */
void create_task(void)
{
    xTaskCreate((TaskFunction_t )start_task, "start_task", START_STK_SIZE, NULL, START_TASK_PRIO, &StartTask_Handler);
}

/*
 * start_task�������ܹܡ���
 * ��ֻ���𴴽� IMU��ͨ�š����ݴ����ʹ��ڷ���������ɺ�ɾ���Լ���
 * pvParameters �� FreeRTOS Ԥ�������������������û��ʹ�ã����Կ�����ʱ���ԡ�
 */
void start_task(void *pvParameters)
{
    taskENTER_CRITICAL();

#if VOFA_DEBUG_MODE
    xTaskCreate(print_task,    "print",    PRINT_STK_SIZE,    NULL, PRINT_PRIO,      &PRINT_Task_Handler);
#endif
    xTaskCreate(data_get_task, "imu_get",  DATA_GET_STK_SIZE, NULL, DATA_GET_PRIO,   &DATA_GET_Task_Handler);
#if !VOFA_DEBUG_MODE
	xTaskCreate(data_exchange_task, "data_exchange",  DATA_EXCHANGE_SIZE, NULL, DATA_EXCHANGE_PRIO,   &DATA_Exchange_Handler);
    xTaskCreate(DATA_COMM_task,"nrf_comm", DATA_COMM_SIZE,    NULL, DATA_COMM_PRIO,  &DATA_COMM_Handler);
/* 已去掉云台通信, 不再创建 UART_Trans_task */
#endif
//  xTaskCreate(oled_show_task,"oled",     OLED_SHOW_STK_SIZE,NULL, OLED_SHOW_PRIO,  &OLED_SHOW_Task_Handler);

    vTaskDelete(NULL);
    taskEXIT_CRITICAL();
}

/** @brief ��̬���ݻ�ȡ�� PID �������� */
/*
 * data_get_task����Ƶ��̬����
 * ����ģʽÿԼ 1 ms ���� imu_updata() �� pid_calculate()��
 * ���������ڳ�����̬�Ƕ��١��͡���̬�����Ҫ��������������ֱ��д��� PWM��
 */
void data_get_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
#if VOFA_DEBUG_MODE
        /* �� I2C ���ģʽ�����������ʿ���δ���ӵĴ������� */
#else
        /*
         * ���Ǳ�����ؼ��Ŀ���ѭ��֮һ��
         * - imu_updata()������������/���ٶȼ�/��������̬��
         * - pid_calculate()�����ݵ�ǰ�ǶȺ�Ŀ��Ƕȼ��� Yaw ���������
         *
         * 1 ms ������ζ������Ĵ�������С����Ƶ���������� RTOS ���ȡ�
         */
        imu_updata();
        pid_calculate();
#endif

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
/** @brief ����״̬���ݷ������� */
/*
 * UART_Trans_task���ѵ�ǰ�ǶȺͿ��������͸���λ��/��̨��
 * uart_sand() ��������Ȼƴд�� sand��ʵ�ʹ����� send�����ͣ���
 */
void UART_Trans_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1)
    {
		uart_sand();
        /* 115200 �����ʷ��� 20 �ֽ�����·��Լ�� 1.74 ms�� */
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}
/** @brief ң�����ݽ�������̿������� */
/*
 * data_exchange_task�����̿������ġ�
 * data_change() �����ͨ���ֽڱ���˶�������ÿ 10 �ε���һ���ٶȱջ���
 * ���յ�����Ŀ������� MOTOR_PWM_UPDATE() �������������
 */
void data_exchange_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t motor_control_divider = 0;

    while(1)
    {
        /*
         * ��������൱�ڡ��������ġ���
         * 1. data_change()������ң�������ݡ����µ����ٶ�ָ�
         * 2. ÿ 10 ��ѭ��ִ��һ�� motor_speed_control_update()��
         *    �õ��ͨ���������������ٶȽ���У����
         *
         * �����嶶������Ʈ���ٶȲ��ȣ����Ȳ鿴����� motor.c �е��ٶȱջ��߼���
         */
        data_change();

        motor_control_divider++;
        if (motor_control_divider >= 10)
        {
            motor_control_divider = 0;
            motor_speed_control_update();
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
/** @brief NRF ����ң�ؽ������� */
/*
 * DATA_COMM_task��NRF ���߽�������
 * �յ���Ч���͸��� C_rx_buf������ remote_online ��Ϊ 1������Լ 100 ms û������Ϊ 0��
 * remote_online ��ʧ�������ܷ���Ч�Ĺؼ�״̬������
 */
void DATA_COMM_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    TickType_t lastRxTime = xLastWakeTime;
    
    while(1)
    {
        if(nrf24l01_rx_packet(C_rx_buf) == 0)
        {
            if(C_rx_buf[0] == 0x55 && C_rx_buf[19] == 0xFF)
            {
                lastRxTime = xTaskGetTickCount();
                remote_online = 1;
            }
        }
        else if ((xTaskGetTickCount() - lastRxTime) > pdMS_TO_TICKS(100))
        {
            remote_online = 0;
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2));
    }
}

/** @brief OLED ��ʾ���񣬵�ǰû�д����� */
void oled_show_task(void *pvParameters)
{


    TickType_t xLastWakeTime = xTaskGetTickCount(); // ������һ�λ���ʱ�̣����ڱ��̶ֹ��������ڡ�
    while(1)
    {
	

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50)); 
    }
}

/** @brief �������ݴ�ӡ���񣬵�ǰ����Ϊ 50 ms�� */
void print_task(void *pvParameters)
{
		TickType_t xLastWakeTime = xTaskGetTickCount();
    while(1) 
    {
		imu_updata();
		data_print();
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));
    }
}
