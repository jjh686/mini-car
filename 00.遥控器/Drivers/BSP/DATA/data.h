#ifndef  __DATA_H__
#define __DATA_H__
#include "sys.h"

#define Joystick_Points_kp 0.0002	
extern uint8_t key_num;
extern char key_num_buffer[20];
extern uint8_t key_prev_state[10];
extern uint8_t key_arr[10];
extern uint16_t adc_value[4];
extern int16_t Joystick_value[4];
extern int16_t encoder_value[2];
extern float Joystick_Points_value[4];
extern uint8_t Send_Out[32];

/* 灯条主控回传的装甲板血量与受击统计 */
extern uint16_t armor_hp;               /* 当前血量 (0~10000) */
extern uint16_t armor_hp_max;           /* 最大血量 (10000) */
extern uint16_t armor_hit_cnt;          /* 装甲板累计被击打次数 */
extern uint8_t  armor_hp_online;        /* 1=收到过血量数据 */
extern uint8_t  armor_color_mode;       /* 装甲板当前颜色模式 1~5 (0=未收到) */
extern uint8_t  armor_dead;             /* 1=血量为0死亡状态 */
extern volatile uint8_t nrf_rx_window;  /* 1=NRF正在血量接收窗口, 发送任务需跳过 */
extern char hp_buffer[20];
extern uint8_t key5_cnt;                /* key5按下计数(发给灯条主控切颜色模式) */
extern uint8_t key6_cnt;                /* key6(PB8)按下计数(发给灯条主控清零击打次数并恢复满血10000) */
extern uint8_t key8_cnt;                /* key8按下计数(发给底盘主控开/关小陀螺手动模式) */
extern uint8_t key7_cnt;                /* key7按下计数(发给底盘主控开/关小陀螺自动模式) */
extern uint8_t key1_cnt;                /* key1(PC13)按下计数(发给底盘主控开/关正弦变速小陀螺) */

int16_t map0_4096To128_128WithMaskOpt(uint16_t raw_value);
void floatToTwoSint8(float num, uint8_t* high_byte, uint8_t* low_byte);
float twoSint8ToFloat(uint8_t high_byte, uint8_t low_byte);

uint8_t KeyArr_To_KeyNum(uint8_t key_arr[10]);
void KeyNum_To_BinStr(uint8_t key_num, char *bin_str);
void oled_show_keynum_bin(uint8_t x, uint8_t y, uint8_t key_num, uint8_t size);
float limit_float(float val, float min, float max);
void data_change(void);
void data_print(void);
void oled_show_data(void);

#endif
