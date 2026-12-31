
#include "sys.h"
#include "usart.h"
#include "delay.h"
#include "led.h"
#include "key.h"
#include "malloc.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bmi088.h"
#include "bmi055.h"
#include "ist8310.h"
#include "imu.h"
#include "spi.h"
#include "oled.h"
#include "nrf24l01.h"
#include "pid.h"
#include "my_task.h"
#include "iic_hw.h"
#include "data.h"
#include "motor.h"

/*
 * �������Ķ���ڡ�main() ֻ�����ϵ��ʼ�������� FreeRTOS��
 * �����ĵ��̿�������������ɣ������ǣ���ʼ�� -> ���� -> data_change() -> ��� PWM��
 * ������������usart_init(115200)��pwm_init(16799, 0)������ֻ����ע�ͣ����ı��߼���
 */

/*
 * ��������˳��˵����
 * 1. �ȳ�ʼ��STM32ʱ�ӡ���ʱ�ʹ��ڣ���֤��������������������
 * 2. �ٳ�ʼ��LED�������������SPI��I2C�ȵײ����裻
 * 3. ֮������BMI088/IST8310/IMU��ң��ͨ�ţ�
 * 4. ��󴴽�FreeRTOS���񣬽���ѭ�����ơ�
 *
 * ���ֶ�����ʱ���鰴���˳�򿴣�
 * "�ײ��ʼ�� -> IMU/ң�زɼ� -> ���ݴ��� -> ������� -> �������"
 */


/*
 * main��������Ƭ���������㡣
 * ���ﰴ˳����ɡ�����Ӳ����ʼ�� -> ������/ͨ�ų�ʼ�� -> �������� -> ��������������
 * main ���������𲻶϶�ȡҡ�ˣ����� FreeRTOS �󣬳��������������� task��
 */
int main(void)
{
    uint8_t bmi_status;
    uint8_t mag_status;

	//data.h��������VOFA_DEBUG_MODE���ڻ����˶�ģʽ
	
    HAL_Init();                         
	sys_stm32_clock_init(336, 8, 2, 7); //ʱ��������168MHz
    delay_init(168);//������ʱ���ߵ�ǰʱ����168MHz                   
    usart_init(115200);                 
    led_init(); 

	LED3(1);

	printf("check1 boot\r\n");

#if !VOFA_DEBUG_MODE
    key_init();                         
    motor_init();               
	pwm_init(16799, 0);//PWMƵ�� = ��ʱ��ʱ�� �� ((PSC + 1) �� (ARR + 1))
	spi2_init();
#endif
	iic_init();
	printf("check2 iic ok\r\n");


#if !VOFA_DEBUG_MODE
	nrf24l01_init();
#endif
	
	bmi_status = BMI055_init();
	if (bmi_status != 0U)
	{
		bmi_status = BMI088_init();
	}
	mag_status = ist8310_init();
	if ((bmi_status != 0U) || (mag_status != 0U))
	{
		iic_bus_recover();
		if (bmi_status != 0U)
		{
			bmi_status = BMI055_init();
			if (bmi_status != 0U)
			{
				bmi_status = BMI088_init();
			}
		}
		if (mag_status != 0U)
		{
			mag_status = ist8310_init();
		}
	}
	printf("check3 bmi=%d ist=%d\r\n", bmi_status, mag_status);
	imu_init();
	printf("check5 imu ok\r\n");

#if !VOFA_DEBUG_MODE
	NRF_check();
	data_init();
#endif


	create_task();
	printf("check6 task ok\r\n");//�������FreeRTOS--xTaskCreate����
	vTaskStartScheduler();//ִ������
//�����������£�
//User/main.c
//    ��
//create_task()
//    ��
//data_exchange_task()
//    ��
//data_change()
//    ��
//OmniKinematics()
//    ��
//MOTOR_PWM_UPDATE()
//    ��
//motor1_move() ~ motor4_move()

}
