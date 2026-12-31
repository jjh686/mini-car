#include "data.h"
#include "sys.h"
#include "delay.h"
#include "stdlib.h"
#include "math.h"
#include "usart.h"
#include "led.h"
#include "my_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "adc.h"
#include "encoder.h"
#include "oled.h"
#include "key.h"
#include "nrf24L01.h"

uint8_t key_num = {0};
uint8_t key_arr[10] = {1,1,1,1,1,1,1,1,1,1}; 
uint8_t key_prev_state[10] = {1,1,1,1,1,1,1,1,1,1};
char lx_buffer[20];
char ly_buffer[20];
char rx_buffer[20];
char ry_buffer[20];
char key_num_buffer[20];
char l_en[20];
char r_en[20];

uint16_t adc_value[4] = {0};
uint8_t Send_Out[32] = {0};

/* 灯条主控回传的装甲板血量与受击统计 */
uint16_t armor_hp = 0;
uint16_t armor_hp_max = 0;
uint16_t armor_hit_cnt = 0;     /* 装甲板累计被击打次数 */
uint8_t  armor_hp_online = 0;
uint8_t  armor_color_mode = 0;  /* 装甲板当前颜色模式 1~5 (0=未收到) */
uint8_t  armor_dead = 0;        /* 1=血量为0死亡状态 */
volatile uint8_t nrf_rx_window = 0;
char hp_buffer[20];

/* key5(PB9, 装甲板颜色模式切换键)按下计数: 每按一次+1, 放入Send_Out[12]发给灯条主控 */
uint8_t key5_cnt = 0;
static uint8_t key5_toggle_prev = 1;    /* key_arr[4]上次状态(1=未翻转) */
static uint32_t key5_last_tick = 0;     /* 上次有效按键时刻, 用于消抖锁定 */

/* key6(PB8, 装甲板受击次数清零+血量重置回10000)按下计数: 每按一次+1, 放入Send_Out[20]发给灯条主控 */
uint8_t key6_cnt = 0;
static uint8_t key6_toggle_prev = 1;    /* key_arr[5]上次状态(1=未翻转) */
static uint32_t key6_last_tick = 0;     /* 上次有效按键时刻, 用于消抖锁定 */

/* key8(PB4, 小陀螺手动模式)按下计数: 每按一次+1, 放入Send_Out[15]发给底盘主控 */
uint8_t key8_cnt = 0;
static uint8_t key8_toggle_prev = 1;    /* key_arr[7]上次状态(1=未翻转) */
static uint32_t key8_last_tick = 0;     /* 上次有效按键时刻, 用于消抖锁定 */

/* key7(PB5, 小陀螺自动模式: 左转2s/右转2s循环)按下计数: 放入Send_Out[16] */
uint8_t key7_cnt = 0;
static uint8_t key7_toggle_prev = 1;    /* key_arr[6]上次状态(1=未翻转) */
static uint32_t key7_last_tick = 0;     /* 上次有效按键时刻, 用于消抖锁定 */

/* key1(PC13, 正弦变速小陀螺: 顺时针速度30~100正弦变化)按下计数: 放入Send_Out[18] */
uint8_t key1_cnt = 0;
static uint8_t key1_toggle_prev = 1;    /* key_arr[0]上次状态(1=未翻转) */
static uint32_t key1_last_tick = 0;     /* 上次有效按键时刻, 用于消抖锁定 */
int16_t Joystick_value[4] = {0};
int16_t encoder_value[2] = {0};
float Joystick_Points_value[4];


/*
	帧格式(纯底盘模式, 已去掉云台积分控制)
	[0]=0x55 [1]=按键 [2]/[13]=左编码器低/高(有符号, 小陀螺转速) [3]/[14]=右编码器低/高(有符号)
	[4..5]=左摇杆LX实时值(-128~+128, 底盘左右转向) [6..7]=左摇杆LY(0, 已去云台)
	[8..9]=右摇杆RX(-128~+128, 底盘平移X) [10..11]=右摇杆RY(-128~+128, 底盘平移Y)
	[12]=key5按下计数(切灯条颜色) [15]=key8按下计数 [16]=key7按下计数
	[17]=死亡标志(0xA5=血量为0) [18]=key1按下计数 [19]=0xff
	[20]=key6按下计数(清零受击次数+恢复满血10000) [21]=0x5A(扩展字段有效标志)
*/
void data_change(void)
{
	
		// 获取按键状态
		key_scan();

		/* 死亡判定: 血量为0(且收到过血量数据) */
		armor_dead = (armor_hp_online != 0) && (armor_hp == 0);

		// 左编码器按键(PA4)扫描: 按下清零L
		encoder_key_scan();

		// 获取编码器值
		encoder_value[0] = encoder_l();
		encoder_value[1] = encoder_r();	
	
		// 遥控器值-128 到 +128
		Joystick_value[0] = map0_4096To128_128WithMaskOpt(adc_value[2]); // lx (底盘左右转向)
		Joystick_value[1] = map0_4096To128_128WithMaskOpt(adc_value[3]); // ly (已去云台, 保留采集)
		Joystick_value[2] = map0_4096To128_128WithMaskOpt(adc_value[1]); // rx (底盘平移)
		Joystick_value[3] = map0_4096To128_128WithMaskOpt(adc_value[0]); // ry (底盘平移)

		/* 已去掉云台角度积分: 直接发送左摇杆LX实时值控制纯底盘转向 */
		Joystick_Points_value[0] = 0.0f;
		Joystick_Points_value[1] = 0.0f;

		floatToTwoSint8((float)Joystick_value[0], &Send_Out[4], &Send_Out[5]);   // lx: 底盘转向
		floatToTwoSint8(0.0f,                     &Send_Out[6], &Send_Out[7]);   // ly: 已去云台
		floatToTwoSint8((float)Joystick_value[2], &Send_Out[8], &Send_Out[9]);   // rx: 底盘平移
		floatToTwoSint8((float)Joystick_value[3], &Send_Out[10], &Send_Out[11]); // ry: 底盘平移
		
		Send_Out[0]  = 0x55;
		Send_Out[1]  = key_num;
		/* 编码器值16位有符号小端打包: L=[2]低[13]高, R=[3]低[14]高
		   左编码器: 正数=底盘小陀螺正转, 负数=反转 */
		Send_Out[2]  = (uint8_t)(encoder_value[0] & 0xFF);
		Send_Out[13] = (uint8_t)((encoder_value[0] >> 8) & 0xFF);
		Send_Out[3]  = (uint8_t)(encoder_value[1] & 0xFF);
		Send_Out[14] = (uint8_t)((encoder_value[1] >> 8) & 0xFF);
		Send_Out[19] = 0xff;

		/* key5(PB9)翻转检测: key_arr[4]每翻转一次=按了一次按键5, 切灯条颜色 */
		if(key_arr[4] != key5_toggle_prev){
			key5_toggle_prev = key_arr[4];
			if(HAL_GetTick() - key5_last_tick > 250){
				key5_last_tick = HAL_GetTick();
				key5_cnt++;                 /* 按键计数回绕由uint8自然处理 */
			}
		}
		Send_Out[12] = key5_cnt;            /* 按键计数字节, 灯条主控据此切颜色模式 */

		/* key6(PB8)翻转检测: 按一次将灯条受击次数清零且血量重置回10000 */
		if(key_arr[5] != key6_toggle_prev){
			key6_toggle_prev = key_arr[5];
			if(HAL_GetTick() - key6_last_tick > 250){
				key6_last_tick = HAL_GetTick();
				key6_cnt++;
			}
		}
		Send_Out[20] = key6_cnt;            /* 清零计数, 灯条主控据此重置受击次数与满血 */
		Send_Out[21] = 0x5A;                /* 扩展字段有效标志 */

		/* key8(PB4小陀螺手动模式)翻转检测: 同key5消抖方式, 底盘按计数差切换开关 */
		if(key_arr[7] != key8_toggle_prev){
			key8_toggle_prev = key_arr[7];
			if(!armor_dead && HAL_GetTick() - key8_last_tick > 250){
				key8_last_tick = HAL_GetTick();
				key8_cnt++;                 /* 按键计数回绕由uint8自然处理 */
			}
		}
		Send_Out[15] = key8_cnt;            /* 小陀螺手动模式计数, 底盘主控据此开/关 */

		/* key7(PB5小陀螺自动模式)翻转检测: 同key8消抖方式 */
		if(key_arr[6] != key7_toggle_prev){
			key7_toggle_prev = key_arr[6];
			if(!armor_dead && HAL_GetTick() - key7_last_tick > 250){
				key7_last_tick = HAL_GetTick();
				key7_cnt++;
			}
		}
		Send_Out[16] = key7_cnt;            /* 小陀螺自动模式计数, 底盘主控据此开/关 */

		/* key1(PC13正弦变速小陀螺)翻转检测: 同key7消抖方式, 底盘按计数差开/关 */
		if(key_arr[0] != key1_toggle_prev){
			key1_toggle_prev = key_arr[0];
			if(!armor_dead && HAL_GetTick() - key1_last_tick > 250){
				key1_last_tick = HAL_GetTick();
				key1_cnt++;
			}
		}
		Send_Out[18] = key1_cnt;            /* 正弦变速小陀螺计数, 底盘主控据此开/关 */

		/* 死亡保护: 只置死亡标志, 底盘据此锁死轮电机; 编码器/摇杆控制量照常发送,
		   云台不受影响; 血量恢复100自动解除 */
		Send_Out[17] = armor_dead ? 0xA5 : 0x00;
	}

void data_print(void)
{
		for(int i=0;i<20;i++){
			printf("%2x,",Send_Out[i]);
		}printf("\r\n");
	
//        printf("%x,%d,%d\r\n",key_num,encoder_value[0],encoder_value[1]);
//		printf("%d,%d,%d,%d\r\n",adc_value[0],adc_value[1],adc_value[2],adc_value[3]);
//		printf("%.2f,%.2f\r\n",Joystick_Points_value[0],Joystick_Points_value[1]);
	
//		printf("%d,%d,%d,%d\r\n",Joystick_value[0],Joystick_value[1],Joystick_value[2],Joystick_value[3]);

//		HAL_UART_Transmit(&g_uart1_handle, Send_Out, sizeof(Send_Out), 1000);
//		printf("\r\n");
}
void oled_show_data(void)
{

//		oled_fill(0x00);

//		snprintf(lx_buffer, 8,"lx:%.2f",Joystick_Points_value[0]);
//		snprintf(ly_buffer, 8,"ly:%.2f",Joystick_Points_value[1]);
//		snprintf(rx_buffer, sizeof(rx_buffer),"ry:%+4d",Joystick_value[2]);
//		snprintf(ry_buffer, sizeof(ry_buffer),"rx:%+4d",Joystick_value[3]);
		
//		snprintf(l_en, sizeof(l_en),"len:%+4d",encoder_value[0]);
//		snprintf(r_en, sizeof(r_en),"ren:%+4d",encoder_value[1]);	
		
//		oled_show_string(0 , 0,l_en, 12);
//		oled_show_string(64, 0,r_en, 12);
		
//		oled_show_string(0,  2,lx_buffer, 12);
//		oled_show_string(64, 2,ry_buffer, 12);
//		oled_show_string(0,  4,ly_buffer, 12);
//		oled_show_string(64, 4,rx_buffer, 12);	
	
//		oled_show_keynum_bin(0, 6, key_num, 12);
}



// 优化版：将0-4096映射到-128~128，且屏蔽-10~+10区间
int16_t map0_4096To128_128WithMaskOpt(uint16_t raw_value) 
{
    // 计算映射值（简化公式，去掉冗余的-0）
    int32_t mapped = (int32_t)raw_value * 256 / 4096 - 128;
    
    // 范围限制 + 区间屏蔽（合并判断）
    mapped = (mapped > 128) ? 128 : (mapped < -128) ? -128 : mapped;
    mapped = (mapped >= -20 && mapped <= 20) ? 0 : mapped;
    
    return (int16_t)mapped;
}
/**
  * @brief  带符号浮点数转两个uint8_t（范围-327.68~327.67，两位小数）
  * @param  num: 输入浮点数（范围-327.68~327.67）
  * @param  high_byte: 高位字节输出
  * @param  low_byte: 低位字节输出
  * @note   精度0.01，有效范围-327.68~327.67
  */
void floatToTwoSint8(float num, uint8_t* high_byte, uint8_t* low_byte) 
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
float twoSint8ToFloat(uint8_t high_byte, uint8_t low_byte) 
{
    // 组合为int16_t（注意：高位需要符号扩展）
    int16_t scaled = (int16_t)((high_byte << 8) | low_byte);
    
    // 缩小100倍
    return (float)scaled / 100.0f;
}
// 全局通用 浮点限幅函数，带返回值，Keil 完美编译
float limit_float(float val, float min, float max)
{
    val = (val < min) ? min : val;
    val = (val > max) ? max : val;
    return val;
}
/**
 * @brief  将10位按键数组key_arr转换为8位key_num（映射前8个按键）
 * @param  key_arr  输入：10位按键状态数组（元素为0/1，0=按下，1=未按）
 * @retval key_num  输出：8位无符号整数，每一位对应key_arr前8个按键状态
 * @note   映射规则：key_arr[0]→key_num第7位，key_arr[1]→第6位...key_arr[7]→第0位
 */
uint8_t KeyArr_To_KeyNum(uint8_t key_arr[10])
{
    if(key_arr == NULL) return 0xFF; // 空指针保护，返回默认值（全1=无按键）
    
    uint8_t key_num = 0; // 初始化key_num为0
    
    // 遍历key_arr前8位，映射到key_num的8个二进制位
    for(uint8_t i = 0; i < 8; i++)
    {
        // 仅当key_arr[i]为0（按键按下）时，将key_num对应位清0；否则为1（未按）
        // 逻辑：key_num的第(7-i)位 = key_arr[i]（1=未按，0=按下）
        if(key_arr[i] == 1)
        {
            key_num |= (1 << (7 - i)); // 未按则对应位设1
        }
        // 按下则对应位保持0（无需操作，因key_num初始为0）
    }
    
    return key_num;
}
// 新增：将8位key_num转为"11111111"格式的纯二进制字符串
void KeyNum_To_BinStr(uint8_t key_num, char *bin_str)
{
    if(bin_str == NULL) return; // 空指针保护
    uint8_t i;
    // 逐位解析：从最高位（第7位）到最低位（第0位）
    for(i = 0; i < 8; i++)
    {
        // 按位与判断当前位是1还是0，转为字符'1'/'0'
        bin_str[i] = (key_num & (1 << (7 - i))) ? '1' : '0';
    }
    bin_str[8] = '\0'; // 字符串结束符，避免乱码
}

// 新增：在OLED上显示key_num的二进制值
void oled_show_keynum_bin(uint8_t x, uint8_t y, uint8_t key_num, uint8_t size)
{
    char bin_str[9] = {0}; // 存储8位二进制字符串（+结束符）
    KeyNum_To_BinStr(key_num, bin_str); // 转换为二进制字符串
    
    // 先显示标签，再显示二进制值（示例：标签"Key:" + 二进制值）
    oled_show_string(x, y, "Key:", size);          // 显示标签
    oled_show_string(x + size*2, y, bin_str, size); // 显示二进制值（偏移标签宽度）
}
