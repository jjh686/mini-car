# RoboMaster 2026 步兵机器人嵌入式固件（mini）

RoboMaster 2026 赛季步兵机器人的嵌入式控制工程，包含遥控器、底盘主控、灯条主控、发射机构与 yaw 4310 五个独立 STM32 工程，基于 STM32 HAL + FreeRTOS + NRF24L01 无线通信。

> 本仓库为固件源码仓库：不包含 Keil 编译产物（`Output/`）、历史归档副本（`Mini/`，含重复旧版本、Keil DFP 包、硬件 CAD / 3D 模型）以及采样导出数据（`exports/`）。

## 工程一览

| 工程 | 目标芯片 | 主要功能 | Keil 工程 |
| --- | --- | --- | --- |
| `00.遥控器` | STM32F103C8 | 双摇杆/左右编码器/按键采集，OLED 显示（HP / HIT / MODE / K5 / 编码器），NRF24L01 周期发送遥控帧并同步接收灯条回传血量与受击次数 | `00.遥控器/Projects/MDK-ARM/atk_f103.uvprojx` |
| `01.底盘主控 - 稳定` | STM32F407VE | FreeRTOS 三任务：1 ms IMU 姿态解算（BMI088 + IST8310 十轴 Mahony）、1 ms 纯底盘解算（右摇杆平移 + 左摇杆转向 + 左编码器小陀螺）、10 ms 四路编码器速度平衡环；NRF24L01 接收遥控帧（`remote_online` 100 ms 超时门控） | `01.底盘主控 - 稳定/Projects/MDK-ARM/atk_f407.uvprojx` |
| `03.灯条主控` | STM32F103C8 | 装甲板血量 0~10000 / 受击计数 / WS2812 灯效（红蓝绿黄紫五色 + 受击白闪 + 归零灭灯 10 s 复活）；key5 切色、key6 清零；按遥控器同步邀约（或 200 ms 兜底）回传血量帧；OLED 单行按需刷新 | `03.灯条主控/Projects/MDK-ARM/stm32f103.uvprojx` |
| `04.发射机构` | STM32F103C8 | 发射机构摩擦轮 / 拨弹控制 | `04.发射机构/Projects/MDK-ARM/atk_f103.uvprojx` |
| `08.yaw_4310` | STM32F103C8 | yaw 轴 4310 电机控制 | `08.yaw_4310/08.yaw_4310/Projects/MDK-ARM/stm32f103.uvprojx` |

## 无线通信协议（NRF24L01，32 字节，2 Mbps）

- **A → B 遥控帧**：频道 30，地址 `ADDR_AB = {0x11,0x22,0x33,0x44,0x55}`
  - `[0]=0x55`，`[1]=key_num`
  - `[2]/[13]` 左编码器（int16 小端，±100，小陀螺转速）
  - `[3]/[14]` 右编码器
  - `[4..5]=LX`（左摇杆转向）、`[6..7]=LY`（已固定为 0）、`[8..9]=RX`、`[10..11]=RY`（右摇杆平移）
  - `[12]=key5 计数`（灯条切色）、`[15]=key8`、`[16]=key7`、`[17]=死亡标志(0xA5)`、`[18]=key1`、`[19]=0xFF`
  - `[20]=key6 计数`、`[21]=0x5A`（扩展字段有效）、`[22]=同步回传序号(非 0)`、`[23]=0xA6`（同步回传邀约，每 5 帧发一次）
- **B → A 血量帧**：频道 50，地址 `ADDR_BA = {0x66,0x77,0x88,0x99,0x00}`
  - `[0]=0xAA`、`[1..2]=当前血量(大端)`、`[3..4]=最大血量(10000)`、`[5]=颜色模式 1~5`、`[6..7]=累计受击次数(大端)`、`[19]=0xFF`
- **同步时序**：遥控器每 5 帧发送带 `0xA6` 邀约的遥控帧后立即切频道 50 打开最长 14 ms 接收窗口；灯条收到邀约延时 2 ms 后立即回传血量帧并切回频道 30 接收；无邀约时灯条每 ~200 ms 兜底回传。

## 开发环境

- Keil MDK5（ARMCC V5.06 update 5 / AC5）
- STM32Cube HAL 库 + FreeRTOS（源码随各工程 `Drivers/`、`Middlewares/` 目录提供）
- 烧录 / 调试：CMSIS-DAP（OpenOCD 或 XR-DAP）等 SWD 调试器
  - 底盘主控：`stm32f4x.cfg`；其余 F103 工程：`stm32f1x.cfg`
- 设备支持包（Keil DFP）按各 `.uvprojx` 中 `PackID` 安装（STM32F1xx_DFP、STM32F4xx_DFP）

## 编译与烧录

1. 用 Keil MDK 打开对应工程的 `.uvprojx`，直接 Build / Rebuild。
2. 通过 SWD 调试器下载生成的 `.axf` / `.hex`。
3. 板子外设接线（NRF24L01 SPI、BMI088/IST8310 I2C、WS2812、OLED、编码器等）见各工程 `Drivers/BSP` 源码中的引脚定义。

## 许可

MIT License，见 [LICENSE](LICENSE)。
