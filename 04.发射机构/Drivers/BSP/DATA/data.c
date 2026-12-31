#include "data.h"
#include "stdio.h"
#include "motor.h"
#include "nrf24L01.h"
#include "delay.h"
#include "led.h"
#include "math.h"
#include "ws2812b.h"
#include "Biu.h"

/* 流水灯LED数量: 必须与ws2812b.c里的LED_COUNT保持一致 */
#define LAUNCH_LED_COUNT   9
/* 摩擦轮开启阈值: speed[0]>此值视为摩擦轮电机开启(对应遥控器右编码器R>=9) */
#define WHEEL_ON_TH        1024

/* 装甲板5色表: 与灯条主控main.c的mode_color完全一致(红蓝绿黄紫) */
static const uint8_t mode_color[5][3] = {
    {255, 0,   0},      /* 0 红 */
    {0,   0,   255},    /* 1 蓝 */
    {0,   255, 0},      /* 2 绿 */
    {255, 255, 0},      /* 3 黄 */
    {160, 32,  240}     /* 4 紫 */
};

uint8_t Receive[33];

int speed[2];

uint8_t key5_cnt_last = 0;   /* 遥控帧[12]key5计数上次值(颜色模式切换) */
uint8_t color_mode = 0;      /* 当前颜色模式0~4, 与装甲板同步 */
uint8_t robot_dead = 0;      /* 1=血量为0(遥控帧[17]==0xA5): 灯条熄灭 */
uint8_t wheel_on = 0;        /* 1=摩擦轮开启: 流水灯模式 */

static uint8_t  strip_off = 0;          /* 灯条当前处于熄灭状态(避免重复刷新) */
static uint8_t  last_static_mode = 0xFF;/* 上次静态显示的颜色模式(变化才刷新) */
static uint8_t  in_flow = 0;            /* 当前处于流水灯模式 */
static uint8_t  flow_idx = 0;           /* 流水灯当前点亮位置 */
static uint32_t last_flow_tick = 0;     /* 上次流水推进时刻 */

void motor_contral(void)
{
	Biu_pwm_compare_set(speed[0]);

	if((Receive[0] == 0x55) && (Receive[19] == 0xff) && (speed[0] > 1024)){
		if((Receive[1] & 0x20) != 0x20){
			GO_forward();
			pwm1_compare_set(300);
		}else if((Receive[1] & 0x10) != 0x10){
			GO_back();
			pwm1_compare_set(500);
		}else{pwm1_compare_set(0);}
	}else{pwm1_compare_set(0);}

}

void light_contral(void)
{
	if(robot_dead){
		/* 血量为0: 灯条熄灭(只刷新一次, 恢复100后遥控器自动清死亡标志) */
		if(!strip_off){
			WS2812_SetALL(0, 0, 0);
			WS2812_Updata();
			strip_off = 1;
			in_flow = 0;
			last_static_mode = 0xFF;
		}
		return;
	}
	strip_off = 0;

	if(wheel_on){
		/* 摩擦轮开启: 流水灯模式, 颜色=装甲板当前颜色
		   速度联动: 右编码器R越大->摩擦轮越快->speed[1]越小->流水越快 */
		in_flow = 1;
		if(HAL_GetTick() - last_flow_tick >= (uint32_t)speed[1]){
			last_flow_tick = HAL_GetTick();
			WS2812_SetALL(0, 0, 0);
			WS2812_Set(flow_idx, mode_color[color_mode][0], mode_color[color_mode][1], mode_color[color_mode][2]);
			WS2812_Updata();
			flow_idx = (flow_idx + 1) % LAUNCH_LED_COUNT;
		}
	}else{
		/* 摩擦轮未开/停转: 灯条与装甲板颜色同步显示(静态, 颜色变化才刷新) */
		if(in_flow){ in_flow = 0; last_static_mode = 0xFF; }    /* 从流水切回: 强制刷新一次 */
		if(last_static_mode != color_mode){
			WS2812_SetALL(mode_color[color_mode][0], mode_color[color_mode][1], mode_color[color_mode][2]);
			WS2812_Updata();
			last_static_mode = color_mode;
		}
	}
	LED2_TOGGLE();
}

void data_change(void)
{
	if(NRF24L01_RxPacket(Receive)==0){
		if((Receive[0] == 0x55) && (Receive[19] == 0xff)){
			/* 血量状态: 遥控帧[17]==0xA5=死亡(血量为0), 血量恢复100后遥控器自动清标志 */
			robot_dead = (Receive[17] == 0xA5);
			/* 颜色模式: 与灯条主控同款算法, key5计数[12]每+1切一色(计数差=切换次数) */
			if(Receive[12] != key5_cnt_last){
				color_mode = (color_mode + (uint8_t)(Receive[12] - key5_cnt_last)) % 5;
				key5_cnt_last = Receive[12];
			}
		}
	}
	speed[0] = LIMIT(1000+ Receive[3]*3,0,1200);
	speed[1] = LIMIT(70  - Receive[3]  ,10,70 );
	wheel_on = (speed[0] > WHEEL_ON_TH) ? 1 : 0;
}

void data_print(void)
{
//		printf("进入数据接收模式\n");
		for(int i=0;i<20;i++){
			printf("%2x ",Receive[i]);
		}printf("\n");

}
/**
  * @brief  带符号浮点数转两个uint8_t（范围-327.68~327.67，两位小数）
  * @param  num: 输入浮点数（范围-327.68~327.67）
  * @param  high_byte: 高位字节输出
  * @param  low_byte: 低位字节输出
  * @note   精度0.01，有效范围-327.68~327.67
  */
void float_to_two_uint8_signed(float num, uint8_t* high_byte, uint8_t* low_byte)
{
    // 范围检查（可选）
    if(num > 327.67f) num = 327.67f;
    if(num < -327.68f) num = -327.68f;

    // 放大100倍并四舍五入
    int16_t scaled = (int16_t)(round(num * 100.0f));

    // 将int16_t拆分为两个字节
    *high_byte = (scaled >> 8) & 0xFF;
    *low_byte = scaled & 0xFF;
}

/**
  * @brief  两个uint8_t还原为带符号浮点数
  * @param  high_byte: 高位字节
  * @param  low_byte: 低位字节
  * @retval 还原的浮点数（范围-327.68~327.67）
  */
float two_uint8_to_float_signed(uint8_t high_byte, uint8_t low_byte)
{
    // 组合为int16_t（注意：高位需要符号扩展）
    int16_t scaled = (int16_t)((high_byte << 8) | low_byte);

    // 缩小100倍
    return (float)scaled / 100.0f;
}
