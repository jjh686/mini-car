#include "sys.h"
#include "uart1.h"
#include "delay.h"
#include "LED.h"
#include "key.h"
#include "pwm.h"
#include "ws2812b.h"
#include "nrf24L01.h"
#include "can.h"
#include "oled.h"
extern uint8_t key_count;
char buf[20];
uint8_t Receive[32]={0};
uint8_t Send_HP[32]={0};        /* B->A 血量与受击次数回传帧 */
uint8_t hp_tx_cnt = 0;          /* 无同步信号时的兜底回传周期计数 */
uint8_t oled_cnt = 0;           /* OLED刷新节流计数 */

/* ==================== 装甲板血量与受击统计 ====================
 * 装甲板受击信号: PB12/PB13/PB14/PB15(KEY1~KEY4), 上升沿=受击
 * 血量规则: 初始10000, 每次受击-1(受击次数+1, 与血量1:1对应),
 *           减到0装甲板2812全灭, 熄灭10秒后自动恢复10000;
 *           按遥控器KEY6(PB8)可随时将受击次数清零并恢复满血10000
 * ============================================================== */
#define ARMOR_PINS_NUM      4
#define ARMOR_HP_MAX        10000U
#define ARMOR_HIT_STEP      1U      /* 每次受击扣血量(1:1对应击打次数) */
#define ARMOR_REVIVE_MS     10000U  /* 熄灭后自动复活时间 */
#define HIT_FLASH_MS        240U    /* 击打灯效持续时长 */

/* 5种颜色模式: 红 蓝 绿 黄 紫 */
const uint8_t mode_color[5][3] = {
    {255, 0,   0},      /* 0 红 */
    {0,   0,   255},    /* 1 蓝 */
    {0,   255, 0},      /* 2 绿 */
    {255, 255, 0},      /* 3 黄 */
    {160, 32,  240}     /* 4 紫 */
};

uint16_t armor_hp = ARMOR_HP_MAX;                   /* 当前血量 0~10000 */
uint16_t armor_hit_cnt = 0;                         /* 装甲板累计被击打次数 */
uint8_t  color_mode = 0;                            /* 当前颜色模式 0~4 */
uint8_t  armor_prev[ARMOR_PINS_NUM] = {0,0,0,0};    /* 装甲板引脚上次状态 */
uint8_t  key5_cnt_last = 0;                         /* 遥控帧[12]key5按下计数上次值 */
uint8_t  key6_cnt_last = 0;                         /* 遥控帧[20]key6清零计数上次值 */
uint8_t  rx_cnt_synced = 0;                         /* 上电首帧同步计数标志 */
uint8_t  last_sync_seq = 0;                         /* 遥控帧[22]同步回传邀约序号 */
uint8_t  hp_reply_pending = 0;                      /* 1=收到遥控器同步邀约, 需立刻回传血量帧 */
uint8_t  rx_link_ok = 0;                            /* 1=收到过遥控帧(A->B链路通) */
uint8_t  hit_flash_active = 0;                      /* 1=正在播放受击白闪灯效 */
uint32_t rx_pkt_cnt = 0;                            /* 累计收到有效遥控帧计数 */
uint32_t hp_tx_ok_cnt = 0;                          /* 累计成功收到遥控器ACK的回传次数 */
uint32_t last_rx_tick = 0;                          /* 最近一次收到遥控帧的时间 */
uint32_t hit_tick = 0;                              /* 最近一次受击时间 */
uint32_t dead_tick = 0;                             /* 血量归零时间 */

/* OLED按需单行刷新缓存(避免每200ms全刷4行阻塞30~50ms错过受击/同步窗口) */
static uint16_t disp_hp = 0xFFFF;
static uint16_t disp_hit = 0xFFFF;
static uint8_t  disp_mode = 0xFF;
static uint8_t  disp_rx_ok = 0xFF;
static uint8_t  disp_key5_c = 0xFF;

/**
 * @brief  装甲板受击检测(PB12~PB15, 上升沿=受击)
 * @retval 1=有装甲板被击打 0=无
 */
static uint8_t armor_scan(void)
{
    const uint16_t pins[ARMOR_PINS_NUM] = {GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15};
    uint8_t hit = 0;

    for(uint8_t i = 0; i < ARMOR_PINS_NUM; i++)
    {
        uint8_t cur = (HAL_GPIO_ReadPin(GPIOB, pins[i]) == GPIO_PIN_SET) ? 1 : 0;
        if(cur && !armor_prev[i]) hit = 1;      /* 上升沿: 受击 */
        armor_prev[i] = cur;
    }
    return hit;
}

/**
 * @brief  更新装甲板受击扣血、计数与复活状态
 */
static void armor_update(void)
{
    if(armor_hp > 0)
    {
        if(armor_scan())
        {
            hit_tick = HAL_GetTick();
            hit_flash_active = 1;
            if(armor_hit_cnt < 65535U) armor_hit_cnt++;
            if(armor_hp > ARMOR_HIT_STEP) armor_hp -= ARMOR_HIT_STEP;
            else                          armor_hp = 0;

            if(armor_hp == 0) dead_tick = HAL_GetTick();    /* 开始10s熄灭计时 */
        }
    }
    else if(HAL_GetTick() - dead_tick >= ARMOR_REVIVE_MS)
    {
        armor_hp = ARMOR_HP_MAX;                            /* 10s后自动恢复满血 */
    }

    if(hit_flash_active && (HAL_GetTick() - hit_tick >= HIT_FLASH_MS))
    {
        hit_flash_active = 0;
    }
}

/**
 * @brief  排空NRF24L01 RX FIFO中的遥控帧并处理key5切色、key6清零与同步邀约
 * @note   单次最多读取4帧(硬件RX FIFO深度为3), 防止SPI异常死循环
 */
static void nrf_poll_rx(void)
{
    uint8_t cnt = 0;
    while (cnt++ < 4 && NRF24L01_RxPacket(Receive) == 0)
    {
        /* 校验遥控帧头[0]=0x55和帧尾[19]=0xFF */
        if (Receive[0] == 0x55 && Receive[19] == 0xFF)
        {
            last_rx_tick = HAL_GetTick();
            rx_link_ok = 1;
            rx_pkt_cnt++;

            if (!rx_cnt_synced)
            {
                key5_cnt_last = Receive[12];
                if (Receive[21] == 0x5A)
                {
                    key6_cnt_last = Receive[20];
                }
                rx_cnt_synced = 1;
            }
            else
            {
                /* 遥控key5切换颜色模式(按键计数法) */
                if (Receive[12] != key5_cnt_last)
                {
                    color_mode = (color_mode + (uint8_t)(Receive[12] - key5_cnt_last)) % 5;
                    key5_cnt_last = Receive[12];
                }

                /* 遥控key6清零: 击打次数归0、血量重置回满血10000、灯条保持常亮 */
                if (Receive[21] == 0x5A && Receive[20] != key6_cnt_last)
                {
                    key6_cnt_last = Receive[20];
                    armor_hit_cnt = 0;
                    armor_hp = ARMOR_HP_MAX;
                    dead_tick = 0;
                    hit_flash_active = 0;
                }
            }

            /* 收到遥控器频道50同步回传邀约: 标记立即回传 */
            if (Receive[23] == 0xA6 && Receive[22] != 0 && Receive[22] != last_sync_seq)
            {
                last_sync_seq = Receive[22];
                hp_reply_pending = 1;
            }
        }
    }
}

/**
 * @brief  立刻向遥控器回传一帧血量与击打次数(频道50), 发完切回频道30接收
 */
static void nrf_send_hp_now(void)
{
    uint8_t tx_res;

    Send_HP[0]  = 0xAA;                                         /* 帧头 */
    Send_HP[1]  = (uint8_t)(armor_hp >> 8);                     /* 当前血量高字节 */
    Send_HP[2]  = (uint8_t)(armor_hp & 0xFF);                   /* 当前血量低字节 */
    Send_HP[3]  = (uint8_t)(ARMOR_HP_MAX >> 8);                 /* 最大血量高字节 */
    Send_HP[4]  = (uint8_t)(ARMOR_HP_MAX & 0xFF);               /* 最大血量低字节 */
    Send_HP[5]  = color_mode + 1;                               /* 当前颜色模式号1~5 */
    Send_HP[6]  = (uint8_t)(armor_hit_cnt >> 8);                /* 累计受击次数高字节 */
    Send_HP[7]  = (uint8_t)(armor_hit_cnt & 0xFF);              /* 累计受击次数低字节 */
    Send_HP[19] = 0xff;                                         /* 帧尾 */

    B_nrf24l01_tx_to_A_fast();      /* 切发送模式(频道50, 15次重发覆盖同步窗口) */
    tx_res = NRF24L01_TxPacket(Send_HP);
    B_nrf24l01_rx_from_A_fast();    /* 立刻恢复接收遥控模式(频道30) */

    if (tx_res == TX_OK)
    {
        hp_tx_ok_cnt++;
    }
}

/**
 * @brief  按需单行刷新板载OLED(每次最多刷1行<=8ms, 无变化时0ms开销)
 */
static void oled_refresh_one_dirty_line(void)
{
    if (disp_hp != armor_hp)
    {
        disp_hp = armor_hp;
        sprintf(buf, "HP:%5u ", armor_hp);
        oled_show_string(0, 0, buf, 16);
        return;
    }
    if (disp_hit != armor_hit_cnt)
    {
        disp_hit = armor_hit_cnt;
        sprintf(buf, "HIT:%5u", armor_hit_cnt);
        oled_show_string(0, 2, buf, 16);
        return;
    }
    if (disp_mode != color_mode)
    {
        disp_mode = color_mode;
        sprintf(buf, "MODE: %u ", color_mode + 1);
        oled_show_string(0, 4, buf, 16);
        return;
    }
    if (disp_rx_ok != rx_link_ok || (rx_link_ok && disp_key5_c != Receive[12]))
    {
        disp_rx_ok = rx_link_ok;
        disp_key5_c = Receive[12];
        if (rx_link_ok)
        {
            sprintf(buf, "RX:OK C:%3u", Receive[12]);
        }
        else
        {
            sprintf(buf, "RX:--      ");
        }
        oled_show_string(0, 6, buf, 16);
        return;
    }
}

int main(void)
{
    HAL_Init();
    stm32_clock_init(RCC_PLL_MUL9);

	lde_init();
	key_init();                 /* PB12~15 初始化为下拉输入(装甲板受击信号) */
	dma_init();
	oled_init();
	NRF24L01_Init();
	pwm_init(90-1,0);
    uart1_init(115200);

	printf("running...\r\n");

	nrf2401_chack();
	lde2_on();

	WS2812_SetALL(255,0,0);
	WS2812_Updata();
	delay_ms(10);

	oled_fill(0x00);

    while(1)
    {
/************************接收遥控帧(排空RX FIFO)************************/
        nrf_poll_rx();

        /* 1s内没收到遥控帧 -> 链路失效, OLED显示RX:-- */
        if(HAL_GetTick() - last_rx_tick > 1000) rx_link_ok = 0;

/************************装甲板受击 -> 扣血与受击计数************************/
        armor_update();

/************************同步回传血量与击打次数(命中率接近100%)************************/
        if(hp_reply_pending)
        {
            hp_reply_pending = 0;
            hp_tx_cnt = 0;

            /* 等待2ms让遥控器完成CH30发射并切入CH50接收窗口 */
            delay_ms(2);
            armor_update();         /* 再次采样, 确保刚发生的受击立刻带上 */
            nrf_send_hp_now();
        }
        else if(++hp_tx_cnt >= 100) /* 兜底: 若未收到同步邀约, 每~200ms仍主动发一次 */
        {
            hp_tx_cnt = 0;
            nrf_send_hp_now();
        }

/************************2812灯效输出************************/
        if(armor_hp == 0)
        {
            WS2812_SetALL(0,0,0);                       /* 血量归零: 全灭 */
            WS2812_Updata();
        }
        else if(hit_flash_active)
        {
            /* 击打灯效: 白光闪烁 */
            if(((HAL_GetTick() - hit_tick) / 60) % 2 == 0){
                WS2812_SetALL(255,255,255);
            }else{
                WS2812_SetALL(0,0,0);
            }
            WS2812_Updata();
        }
        else
        {
            /* 正常显示当前模式颜色 */
            WS2812_SetALL(mode_color[color_mode][0], mode_color[color_mode][1], mode_color[color_mode][2]);
            WS2812_Updata();
        }

/************************板载OLED按需单行刷新(每~30ms最多刷1行)************************/
        if(++oled_cnt >= 15)
        {
            oled_cnt = 0;
            oled_refresh_one_dirty_line();
            nrf_poll_rx();          /* 刷完1行立刻收包, 防止错过同步邀约 */
        }

        delay_ms(2);                /* 2ms高频轮询(500Hz): 快速响应受击脉冲与遥控同步包 */
	}
}
/*
遥控帧(A->B, 频道30, 32字节):
  [0]=0x55  [12]=key5切色计数  [19]=0xff
  [20]=key6清零计数  [21]=0x5A(清零有效标志)
  [22]=同步回传序号(非0)  [23]=0xA6(同步回传邀约标志)
血量回传帧(B->A, 频道50, 32字节):
  [0]=0xAA  [1..2]=当前血量(大端)  [3..4]=最大血量(大端)
  [5]=颜色模式号1~5  [6..7]=累计被击打次数(大端)  [19]=0xff
*/
