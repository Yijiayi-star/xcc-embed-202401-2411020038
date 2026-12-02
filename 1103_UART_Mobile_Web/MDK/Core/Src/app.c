/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app.c
  * @brief   实验四：串口上报与手机网页监测（星火 STM32F407ZET6 开发板）
  *
  *         本地通路
  *           DHT11 (PC13/EXTI)  ->  LCD (FSMC NE4)  +  6 位数码管 (FSMC NE3)
  *           软件时钟 TIM6 1 Hz，数码管扫描 TIM7 1 kHz
  *           按键 PE0/PE1/PE2 分别调 时/分/秒（上拉，按下为低）
  *         上报通路
  *           USART1 (PA9/PA10)  ->  ENV / ERR 文本行
  *         校时通路
  *           上位机 0xFF 探测 + 7 字节日期包  ->  ACK / TIME,OK / INVALID
  *
  *         一次采集尝试 = 一个序号；有效测量发一条 ENV，失败发一条 ERR。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "app.h"
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "proto.h"
#include <string.h>

/* ------------------------- LCD / 数码管 片选地址 -------------------------- */
/* FSMC Bank3 -> 数码管（低 8 位段码、高 8 位位选），Bank4 -> LCD 控制/数据 */
#define LCD_CMD_ADDR    (*(volatile uint16_t *)0x6C000000U)
#define LCD_DATA_ADDR   (*(volatile uint16_t *)0x6C000080U)
#define SEG_ADDR        (*(volatile uint16_t *)0x68000000U)

#define LCD_WIDTH       320U
#define LCD_HEIGHT      240U

#define COLOR_WHITE     0xFFFFU
#define COLOR_BLACK     0x0000U
#define COLOR_BLUE      0x001FU
#define COLOR_GREEN     0x07E0U
#define COLOR_RED       0xF800U
#define COLOR_YELLOW    0xFFE0U

/* 界面配色：时间条（亮绿底 + 暗红数字），与参考版式一致 */
#define COLOR_TIME_BAND 0x07E0U
#define COLOR_TIME_TEXT 0xC800U
#define UI_LEFT_MARGIN  8U

/* 时间条：比 8 位时分秒（2 倍字 128 px）略宽、水平居中，左右留白 */
#define UI_BAND_X       72U
#define UI_BAND_Y       30U
#define UI_BAND_W       176U
#define UI_BAND_H       40U

#define DHT_SAMPLE_PERIOD_MS   2000U   /* DHT11 采样周期，手册要求不小于 1 s */

/* T7 故障注入开关：只在“测试副本”里改成 1，用来验收 ERR 分支与过期判定；
   正式提交与实板验收必须保持 0，不得用模拟结果代替真实硬件结果。 */
#define APP_TEST_FORCE_DHT_FAIL   0

typedef enum
{
  DHT_IDLE = 0,
  DHT_DRIVE_LOW,
  DHT_WAIT_RESP_FALL,
  DHT_WAIT_RESP_RISE,
  DHT_WAIT_RESP_FALL2,
  DHT_WAIT_BIT_RISE,
  DHT_WAIT_BIT_FALL,
  DHT_WAIT_LAST_RISE,
  DHT_WAIT_COMPLETE
} DhtState;

/* 8x16 ASCII 点阵，可打印区 0x20..0x7E */
static const uint8_t font8x16[95][16] =
{
  /* 00 space */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 01 ! */ {0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00},
  /* 02 " */ {0x00, 0x00, 0x00, 0x6C, 0x6C, 0x6C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 03 # */ {0x00, 0x00, 0x00, 0x24, 0x24, 0xFE, 0x24, 0x48, 0xFE, 0x48, 0x48, 0x48, 0x00, 0x00, 0x00, 0x00},
  /* 04 $ */ {0x00, 0x00, 0x08, 0x3C, 0x48, 0x50, 0x70, 0x1C, 0x16, 0x12, 0x12, 0x7C, 0x10, 0x10, 0x00, 0x00},
  /* 05 % */ {0x00, 0x00, 0x00, 0x62, 0x94, 0x9C, 0x68, 0x10, 0x10, 0x26, 0x69, 0x49, 0x86, 0x00, 0x00, 0x00},
  /* 06 & */ {0x00, 0x00, 0x00, 0x30, 0x48, 0x48, 0x78, 0x30, 0x74, 0x94, 0x8C, 0x8C, 0x76, 0x00, 0x00, 0x00},
  /* 07 ' */ {0x00, 0x00, 0x00, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 08 ( */ {0x00, 0x04, 0x08, 0x10, 0x10, 0x20, 0x20, 0x20, 0x20, 0x20, 0x10, 0x10, 0x08, 0x04, 0x00, 0x00},
  /* 09 ) */ {0x00, 0x40, 0x20, 0x10, 0x10, 0x08, 0x08, 0x08, 0x08, 0x08, 0x10, 0x10, 0x20, 0x40, 0x00, 0x00},
  /* 10 * */ {0x00, 0x00, 0x00, 0x08, 0x2A, 0x1C, 0x1C, 0x2A, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 11 + */ {0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0xFE, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 12 , */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x08, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 13 - */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 14 . */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 15 / */ {0x00, 0x00, 0x02, 0x04, 0x04, 0x0C, 0x08, 0x18, 0x10, 0x10, 0x20, 0x20, 0x40, 0x00, 0x00, 0x00},
  /* 16 0 */ {0x00, 0x00, 0x00, 0x3C, 0x24, 0x42, 0x46, 0x5A, 0x62, 0x42, 0x24, 0x3C, 0x00, 0x00, 0x00, 0x00},
  /* 17 1 */ {0x00, 0x00, 0x00, 0x08, 0x18, 0x28, 0x08, 0x08, 0x08, 0x08, 0x08, 0x3E, 0x00, 0x00, 0x00, 0x00},
  /* 18 2 */ {0x00, 0x00, 0x00, 0x3C, 0x42, 0x02, 0x02, 0x04, 0x0C, 0x18, 0x30, 0x7E, 0x00, 0x00, 0x00, 0x00},
  /* 19 3 */ {0x00, 0x00, 0x00, 0x78, 0x04, 0x04, 0x04, 0x38, 0x04, 0x04, 0x04, 0x78, 0x00, 0x00, 0x00, 0x00},
  /* 20 4 */ {0x00, 0x00, 0x00, 0x18, 0x18, 0x28, 0x68, 0x48, 0x88, 0xFE, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00},
  /* 21 5 */ {0x00, 0x00, 0x00, 0x7C, 0x40, 0x40, 0x40, 0x78, 0x04, 0x04, 0x0C, 0x78, 0x00, 0x00, 0x00, 0x00},
  /* 22 6 */ {0x00, 0x00, 0x00, 0x1C, 0x20, 0x40, 0x5C, 0x62, 0x42, 0x42, 0x66, 0x3C, 0x00, 0x00, 0x00, 0x00},
  /* 23 7 */ {0x00, 0x00, 0x00, 0x7E, 0x02, 0x04, 0x04, 0x08, 0x08, 0x10, 0x10, 0x30, 0x00, 0x00, 0x00, 0x00},
  /* 24 8 */ {0x00, 0x00, 0x00, 0x3C, 0x42, 0x42, 0x66, 0x18, 0x66, 0x42, 0x42, 0x3C, 0x00, 0x00, 0x00, 0x00},
  /* 25 9 */ {0x00, 0x00, 0x00, 0x3C, 0x66, 0x42, 0x42, 0x46, 0x3A, 0x02, 0x04, 0x38, 0x00, 0x00, 0x00, 0x00},
  /* 26 : */ {0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 27 ; */ {0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00, 0x18, 0x18, 0x08, 0x30, 0x00, 0x00, 0x00, 0x00},
  /* 28 < */ {0x00, 0x00, 0x00, 0x00, 0x04, 0x08, 0x10, 0x20, 0x60, 0x10, 0x08, 0x04, 0x00, 0x00, 0x00, 0x00},
  /* 29 = */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 30 > */ {0x00, 0x00, 0x00, 0x00, 0x40, 0x20, 0x10, 0x08, 0x0C, 0x10, 0x20, 0x40, 0x00, 0x00, 0x00, 0x00},
  /* 31 ? */ {0x00, 0x00, 0x00, 0x30, 0x08, 0x04, 0x04, 0x04, 0x38, 0x20, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00},
  /* 32 @ */ {0x00, 0x1C, 0x22, 0x41, 0x41, 0x9D, 0xB5, 0xA5, 0xA5, 0xA5, 0xBE, 0x80, 0x44, 0x38, 0x00, 0x00},
  /* 33 A */ {0x00, 0x00, 0x00, 0x18, 0x28, 0x28, 0x6C, 0x44, 0x44, 0xFE, 0x82, 0x82, 0x00, 0x00, 0x00, 0x00},
  /* 34 B */ {0x00, 0x00, 0x00, 0x7C, 0x42, 0x42, 0x46, 0x7C, 0x42, 0x42, 0x42, 0x7C, 0x00, 0x00, 0x00, 0x00},
  /* 35 C */ {0x00, 0x00, 0x00, 0x1C, 0x22, 0x40, 0x40, 0x40, 0x40, 0x40, 0x22, 0x1C, 0x00, 0x00, 0x00, 0x00},
  /* 36 D */ {0x00, 0x00, 0x00, 0x78, 0x44, 0x42, 0x42, 0x42, 0x42, 0x42, 0x44, 0x78, 0x00, 0x00, 0x00, 0x00},
  /* 37 E */ {0x00, 0x00, 0x00, 0x7C, 0x40, 0x40, 0x40, 0x7C, 0x40, 0x40, 0x40, 0x7C, 0x00, 0x00, 0x00, 0x00},
  /* 38 F */ {0x00, 0x00, 0x00, 0x7C, 0x40, 0x40, 0x40, 0x7C, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00},
  /* 39 G */ {0x00, 0x00, 0x00, 0x38, 0x44, 0x80, 0x80, 0x9C, 0x84, 0x84, 0x44, 0x3C, 0x00, 0x00, 0x00, 0x00},
  /* 40 H */ {0x00, 0x00, 0x00, 0x42, 0x42, 0x42, 0x42, 0x7E, 0x42, 0x42, 0x42, 0x42, 0x00, 0x00, 0x00, 0x00},
  /* 41 I */ {0x00, 0x00, 0x00, 0x7C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x7C, 0x00, 0x00, 0x00, 0x00},
  /* 42 J */ {0x00, 0x00, 0x00, 0x7C, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x44, 0x38, 0x00, 0x00, 0x00, 0x00},
  /* 43 K */ {0x00, 0x00, 0x00, 0x42, 0x44, 0x48, 0x50, 0x60, 0x50, 0x48, 0x44, 0x42, 0x00, 0x00, 0x00, 0x00},
  /* 44 L */ {0x00, 0x00, 0x00, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x3E, 0x00, 0x00, 0x00, 0x00},
  /* 45 M */ {0x00, 0x00, 0x00, 0x26, 0x66, 0x5A, 0x5A, 0x5A, 0x52, 0x42, 0x42, 0x42, 0x00, 0x00, 0x00, 0x00},
  /* 46 N */ {0x00, 0x00, 0x00, 0x62, 0x62, 0x52, 0x52, 0x52, 0x4A, 0x4A, 0x46, 0x46, 0x00, 0x00, 0x00, 0x00},
  /* 47 O */ {0x00, 0x00, 0x00, 0x38, 0x44, 0x82, 0x82, 0x82, 0x82, 0x82, 0x44, 0x38, 0x00, 0x00, 0x00, 0x00},
  /* 48 P */ {0x00, 0x00, 0x00, 0x7C, 0x46, 0x42, 0x42, 0x46, 0x78, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00},
  /* 49 Q */ {0x00, 0x00, 0x38, 0x44, 0x82, 0x82, 0x82, 0x82, 0x82, 0x44, 0x78, 0x10, 0x0E, 0x00, 0x00, 0x00},
  /* 50 R */ {0x00, 0x00, 0x00, 0x78, 0x44, 0x44, 0x44, 0x78, 0x48, 0x4C, 0x44, 0x46, 0x00, 0x00, 0x00, 0x00},
  /* 51 S */ {0x00, 0x00, 0x00, 0x3C, 0x40, 0x40, 0x60, 0x1C, 0x06, 0x02, 0x02, 0x7C, 0x00, 0x00, 0x00, 0x00},
  /* 52 T */ {0x00, 0x00, 0x00, 0xFE, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00},
  /* 53 U */ {0x00, 0x00, 0x00, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x46, 0x3C, 0x00, 0x00, 0x00, 0x00},
  /* 54 V */ {0x00, 0x00, 0x00, 0x41, 0x41, 0x63, 0x22, 0x22, 0x36, 0x14, 0x14, 0x18, 0x00, 0x00, 0x00, 0x00},
  /* 55 W */ {0x00, 0x00, 0x00, 0x41, 0x41, 0x41, 0x69, 0x6B, 0x2A, 0x3A, 0x36, 0x36, 0x00, 0x00, 0x00, 0x00},
  /* 56 X */ {0x00, 0x00, 0x00, 0xC6, 0x64, 0x28, 0x18, 0x18, 0x38, 0x24, 0x46, 0xC3, 0x00, 0x00, 0x00, 0x00},
  /* 57 Y */ {0x00, 0x00, 0x00, 0x82, 0x44, 0x44, 0x28, 0x28, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00},
  /* 58 Z */ {0x00, 0x00, 0x00, 0x7E, 0x04, 0x04, 0x08, 0x18, 0x10, 0x20, 0x20, 0x7E, 0x00, 0x00, 0x00, 0x00},
  /* 59 [ */ {0x00, 0x1C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1C, 0x00, 0x00},
  /* 60 \ */ {0x00, 0x00, 0x40, 0x20, 0x20, 0x10, 0x10, 0x18, 0x08, 0x0C, 0x04, 0x04, 0x02, 0x00, 0x00, 0x00},
  /* 61 ] */ {0x00, 0x38, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x38, 0x00, 0x00},
  /* 62 ^ */ {0x00, 0x00, 0x00, 0x10, 0x28, 0x44, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 63 _ */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 64 ` */ {0x00, 0x00, 0x00, 0x60, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 65 a */ {0x00, 0x00, 0x00, 0x00, 0x18, 0x24, 0x04, 0x3C, 0x44, 0x4C, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 66 b */ {0x00, 0x00, 0x00, 0x40, 0x40, 0x40, 0x5C, 0x66, 0x42, 0x42, 0x42, 0x44, 0x78, 0x00, 0x00, 0x00},
  /* 67 c */ {0x00, 0x00, 0x00, 0x00, 0x3C, 0x20, 0x40, 0x40, 0x40, 0x60, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 68 d */ {0x00, 0x00, 0x00, 0x02, 0x02, 0x02, 0x1E, 0x22, 0x42, 0x42, 0x42, 0x66, 0x3A, 0x00, 0x00, 0x00},
  /* 69 e */ {0x00, 0x00, 0x00, 0x00, 0x3C, 0x66, 0x42, 0x7E, 0x40, 0x60, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 70 f */ {0x00, 0x00, 0x00, 0x0E, 0x10, 0x10, 0x10, 0x7C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00},
  /* 71 g */ {0x00, 0x00, 0x00, 0x3E, 0x44, 0x44, 0x44, 0x78, 0x40, 0x7C, 0x42, 0x42, 0x3C, 0x00, 0x00, 0x00},
  /* 72 h */ {0x00, 0x00, 0x00, 0x40, 0x40, 0x40, 0x58, 0x64, 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0x00, 0x00},
  /* 73 i */ {0x00, 0x00, 0x00, 0x30, 0x30, 0x00, 0x70, 0x10, 0x10, 0x10, 0x10, 0x10, 0x7E, 0x00, 0x00, 0x00},
  /* 74 j */ {0x00, 0x0C, 0x0C, 0x00, 0x7C, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0C, 0x78, 0x00, 0x00},
  /* 75 k */ {0x00, 0x00, 0x00, 0x40, 0x40, 0x40, 0x44, 0x48, 0x50, 0x60, 0x50, 0x48, 0x44, 0x00, 0x00, 0x00},
  /* 76 l */ {0x00, 0x00, 0x00, 0x70, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x7E, 0x00, 0x00, 0x00},
  /* 77 m */ {0x00, 0x00, 0x00, 0x00, 0xFE, 0xDA, 0x92, 0x92, 0x92, 0x92, 0x92, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 78 n */ {0x00, 0x00, 0x00, 0x00, 0x58, 0x64, 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 79 o */ {0x00, 0x00, 0x00, 0x00, 0x3C, 0x66, 0x42, 0x42, 0x42, 0x66, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 80 p */ {0x00, 0x00, 0x00, 0x5C, 0x66, 0x42, 0x42, 0x42, 0x44, 0x78, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00},
  /* 81 q */ {0x00, 0x00, 0x00, 0x1E, 0x22, 0x42, 0x42, 0x42, 0x66, 0x3A, 0x02, 0x02, 0x02, 0x00, 0x00, 0x00},
  /* 82 r */ {0x00, 0x00, 0x00, 0x00, 0x58, 0x64, 0x44, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 83 s */ {0x00, 0x00, 0x00, 0x00, 0x3C, 0x40, 0x40, 0x38, 0x04, 0x04, 0x78, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 84 t */ {0x00, 0x00, 0x00, 0x20, 0x20, 0xFC, 0x20, 0x20, 0x20, 0x20, 0x20, 0x1C, 0x00, 0x00, 0x00, 0x00},
  /* 85 u */ {0x00, 0x00, 0x00, 0x00, 0x44, 0x44, 0x44, 0x44, 0x44, 0x4C, 0x34, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 86 v */ {0x00, 0x00, 0x00, 0x00, 0x22, 0x22, 0x32, 0x14, 0x14, 0x14, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 87 w */ {0x00, 0x00, 0x00, 0x00, 0x82, 0x82, 0x92, 0xAA, 0xAA, 0xAA, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 88 x */ {0x00, 0x00, 0x00, 0x00, 0x66, 0x24, 0x18, 0x18, 0x24, 0x66, 0xC3, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 89 y */ {0x00, 0x00, 0x00, 0x22, 0x22, 0x36, 0x14, 0x14, 0x14, 0x08, 0x08, 0x10, 0x70, 0x00, 0x00, 0x00},
  /* 90 z */ {0x00, 0x00, 0x00, 0x00, 0x7C, 0x08, 0x08, 0x10, 0x20, 0x20, 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00},
  /* 91 { */ {0x00, 0x0C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x60, 0x10, 0x10, 0x10, 0x10, 0x10, 0x0C, 0x00, 0x00},
  /* 92 | */ {0x00, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00},
  /* 93 } */ {0x00, 0x30, 0x08, 0x08, 0x08, 0x08, 0x08, 0x06, 0x08, 0x08, 0x08, 0x08, 0x08, 0x30, 0x00, 0x00},
  /* 94 ~ */ {0x00, 0x00, 0x00, 0x00, 0x00, 0xC4, 0x24, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
};

/* 数码管段码：bit0..bit7 = a b c d e f g dp，1 表示该段点亮。
   本板数码管为共阳结构，段选低电平点亮，因此送出前要取反。 */
static const uint8_t seg_code[10] =
{
  0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

/* 位选同样低电平有效：bit0..bit5 依次对应第 1..6 位数码管 */
static const uint8_t seg_select[6] =
{
  0xFEU, 0xFDU, 0xFBU, 0xF7U, 0xEFU, 0xDFU
};

static const char *const weekday_names[7] =
{
  "Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"
};

static volatile DateTime g_time =
{
  2026U, 12U, 1U, 2U, 14U, 0U, 0U
};

static volatile uint8_t g_clock_dirty = 1U;
static volatile uint8_t g_dht_dirty = 1U;
static volatile uint8_t g_link_dirty = 1U;
static uint8_t g_seg_scan_index = 0U;

static volatile DhtState g_dht_state = DHT_IDLE;
static volatile uint8_t g_dht_bits[40];
static volatile uint8_t g_dht_bit_count = 0U;
static volatile uint32_t g_dht_fall_tick = 0U;
static volatile uint32_t g_dht_rise_tick = 0U;
static volatile uint32_t g_dht_complete_tick = 0U;
static uint32_t g_dht_start_ms = 0U;
static uint32_t g_dht_release_ms = 0U;
static uint32_t g_dht_next_ms = 0U;
static uint8_t g_dht_valid = 0U;
static uint8_t g_dht_error = 0U;
static int16_t g_temperature_x10 = 0;
static int16_t g_humidity_x10 = 0;

static uint16_t g_env_seq = 0U;        /* 采集序号：每启动一次测量自增 */
static volatile uint8_t g_report_pending = 0U;

/* 按键：1 ms 采样一次，连续 20 次为低电平才认作一次按下，松手后才能再次触发 */
#define KEY_DEBOUNCE_CNT   20U
static volatile uint8_t g_key_press[3] = {0U, 0U, 0U};
static uint8_t g_key_low_cnt[3] = {0U, 0U, 0U};

static uint32_t App_EnterCritical(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void App_ExitCritical(uint32_t primask)
{
  if (primask == 0U)
  {
    __enable_irq();
  }
}

/* ------------------------------- LCD driver ------------------------------- */

static void LCD_WriteCmd(uint16_t cmd)
{
  LCD_CMD_ADDR = cmd;
}

static void LCD_WriteData(uint16_t data)
{
  LCD_DATA_ADDR = data;
}

static void LCD_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
  LCD_WriteCmd(0x2AU);
  LCD_WriteData(x0 >> 8);
  LCD_WriteData(x0 & 0xFFU);
  LCD_WriteData(x1 >> 8);
  LCD_WriteData(x1 & 0xFFU);

  LCD_WriteCmd(0x2BU);
  LCD_WriteData(y0 >> 8);
  LCD_WriteData(y0 & 0xFFU);
  LCD_WriteData(y1 >> 8);
  LCD_WriteData(y1 & 0xFFU);

  LCD_WriteCmd(0x2CU);
}

static void LCD_Init(void)
{
  HAL_Delay(50U);

  LCD_WriteCmd(0xCFU);
  LCD_WriteData(0x00U); LCD_WriteData(0xC1U); LCD_WriteData(0x30U);
  LCD_WriteCmd(0xEDU);
  LCD_WriteData(0x64U); LCD_WriteData(0x03U); LCD_WriteData(0x12U); LCD_WriteData(0x81U);
  LCD_WriteCmd(0xE8U);
  LCD_WriteData(0x85U); LCD_WriteData(0x10U); LCD_WriteData(0x7AU);
  LCD_WriteCmd(0xCBU);
  LCD_WriteData(0x39U); LCD_WriteData(0x2CU); LCD_WriteData(0x00U); LCD_WriteData(0x34U); LCD_WriteData(0x02U);
  LCD_WriteCmd(0xF7U);
  LCD_WriteData(0x20U);
  LCD_WriteCmd(0xEAU);
  LCD_WriteData(0x00U); LCD_WriteData(0x00U);
  LCD_WriteCmd(0xC0U);
  LCD_WriteData(0x23U);
  LCD_WriteCmd(0xC1U);
  LCD_WriteData(0x10U);
  LCD_WriteCmd(0xC5U);
  LCD_WriteData(0x3EU); LCD_WriteData(0x28U);
  LCD_WriteCmd(0xC7U);
  LCD_WriteData(0x86U);
  LCD_WriteCmd(0x3AU);
  LCD_WriteData(0x55U);
  LCD_WriteCmd(0x36U);
  LCD_WriteData(0x28U);
  LCD_WriteCmd(0xB1U);
  LCD_WriteData(0x00U); LCD_WriteData(0x18U);
  LCD_WriteCmd(0xB6U);
  LCD_WriteData(0x08U); LCD_WriteData(0x82U); LCD_WriteData(0x27U);
  LCD_WriteCmd(0xF2U);
  LCD_WriteData(0x00U);
  LCD_WriteCmd(0x26U);
  LCD_WriteData(0x01U);
  LCD_WriteCmd(0xE0U);
  LCD_WriteData(0x0FU); LCD_WriteData(0x31U); LCD_WriteData(0x2BU); LCD_WriteData(0x0CU);
  LCD_WriteData(0x0EU); LCD_WriteData(0x08U); LCD_WriteData(0x4EU); LCD_WriteData(0xF1U);
  LCD_WriteData(0x37U); LCD_WriteData(0x07U); LCD_WriteData(0x10U); LCD_WriteData(0x03U);
  LCD_WriteData(0x0EU); LCD_WriteData(0x09U); LCD_WriteData(0x00U);
  LCD_WriteCmd(0xE1U);
  LCD_WriteData(0x00U); LCD_WriteData(0x0EU); LCD_WriteData(0x14U); LCD_WriteData(0x03U);
  LCD_WriteData(0x11U); LCD_WriteData(0x07U); LCD_WriteData(0x31U); LCD_WriteData(0xC1U);
  LCD_WriteData(0x48U); LCD_WriteData(0x08U); LCD_WriteData(0x0FU); LCD_WriteData(0x0CU);
  LCD_WriteData(0x31U); LCD_WriteData(0x36U); LCD_WriteData(0x0FU);
  LCD_WriteCmd(0x11U);
  HAL_Delay(120U);
  LCD_WriteCmd(0x29U);
}

static void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
  uint32_t count;

  if ((x >= LCD_WIDTH) || (y >= LCD_HEIGHT) || (w == 0U) || (h == 0U))
  {
    return;
  }
  if ((x + w) > LCD_WIDTH)
  {
    w = (uint16_t)(LCD_WIDTH - x);
  }
  if ((y + h) > LCD_HEIGHT)
  {
    h = (uint16_t)(LCD_HEIGHT - y);
  }

  LCD_SetWindow(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U));
  count = (uint32_t)w * (uint32_t)h;
  while (count-- != 0U)
  {
    LCD_WriteData(color);
  }
}

static uint8_t LCD_ClampChar(char ch)
{
  if ((ch < 32) || (ch > 126))
  {
    ch = '?';
  }
  return (uint8_t)ch;
}

static void LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg,
                         uint8_t scale_x, uint8_t scale_y)
{
  const uint8_t *glyph;
  uint8_t row;
  uint8_t col;
  uint8_t dx;
  uint8_t dy;
  uint16_t color;
  uint8_t idx = LCD_ClampChar(ch);

  glyph = font8x16[idx - 32U];
  LCD_SetWindow(x, y, (uint16_t)(x + (8U * scale_x) - 1U),
                (uint16_t)(y + (16U * scale_y) - 1U));

  for (row = 0U; row < 16U; row++)
  {
    for (dy = 0U; dy < scale_y; dy++)
    {
      for (col = 0U; col < 8U; col++)
      {
        color = ((glyph[row] & (uint8_t)(0x80U >> col)) != 0U) ? fg : bg;
        for (dx = 0U; dx < scale_x; dx++)
        {
          LCD_WriteData(color);
        }
      }
    }
  }
}

static void LCD_ShowString(uint16_t x, uint16_t y, const char *text, uint16_t fg,
                           uint16_t bg, uint8_t scale)
{
  while (*text != '\0')
  {
    if ((x + (8U * scale)) > LCD_WIDTH)
    {
      break;
    }
    LCD_DrawChar(x, y, *text, fg, bg, scale, scale);
    x = (uint16_t)(x + (8U * scale));
    text++;
  }
}

static void LCD_ShowStringCentered(uint16_t y, const char *text, uint16_t fg,
                                   uint16_t bg, uint8_t scale)
{
  uint16_t width = (uint16_t)(strlen(text) * 8U * scale);
  uint16_t x = (width < LCD_WIDTH) ? (uint16_t)((LCD_WIDTH - width) / 2U) : 0U;
  LCD_ShowString(x, y, text, fg, bg, scale);
}

/* --------------------------- 字符串拼装工具 ------------------------------- */

static char *Append2(char *p, uint8_t value)
{
  *p = (char)('0' + (value / 10U));
  p++;
  *p = (char)('0' + (value % 10U));
  p++;
  return p;
}

static char *AppendUInt(char *p, uint32_t value)
{
  char tmp[10];
  uint8_t n = 0U;

  do
  {
    tmp[n] = (char)('0' + (value % 10U));
    n++;
    value /= 10U;
  } while (value != 0U);

  while (n > 0U)
  {
    n--;
    *p = tmp[n];
    p++;
  }
  return p;
}

static char *AppendText(char *p, const char *text)
{
  while (*text != '\0')
  {
    *p = *text;
    p++;
    text++;
  }
  return p;
}

static void FormatTime(const DateTime *dt, char *out)
{
  out[0] = (char)('0' + (dt->hour / 10U));
  out[1] = (char)('0' + (dt->hour % 10U));
  out[2] = ':';
  out[3] = (char)('0' + (dt->minute / 10U));
  out[4] = (char)('0' + (dt->minute % 10U));
  out[5] = ':';
  out[6] = (char)('0' + (dt->second / 10U));
  out[7] = (char)('0' + (dt->second % 10U));
  out[8] = '\0';
}

static void FormatDate(const DateTime *dt, char *out)
{
  char *p = out;

  p = AppendUInt(p, dt->year);
  *p = '-';
  p++;
  p = Append2(p, dt->month);
  *p = '-';
  p++;
  p = Append2(p, dt->day);
  *p = ' ';
  p++;
  p = AppendText(p, weekday_names[(dt->weekday >= 1U && dt->weekday <= 7U) ?
                                 (dt->weekday - 1U) : 0U]);
  *p = '\0';
}

static void FormatTemperature(int16_t value_x10, char *out)
{
  char *p = out;
  uint16_t magnitude;

  p = AppendText(p, "Temp: ");
  if (value_x10 < 0)
  {
    *p = '-';
    p++;
    magnitude = (uint16_t)(-value_x10);
  }
  else
  {
    magnitude = (uint16_t)value_x10;
  }
  p = AppendUInt(p, (uint32_t)(magnitude / 10U));
  *p = '.';
  p++;
  *p = (char)('0' + (magnitude % 10U));
  p++;
  p = AppendText(p, " C");
  *p = '\0';
}

static void FormatHumidity(int16_t value_x10, char *out)
{
  char *p = out;
  uint16_t magnitude = (uint16_t)value_x10;

  p = AppendText(p, "Humi: ");
  p = AppendUInt(p, (uint32_t)(magnitude / 10U));
  *p = '.';
  p++;
  *p = (char)('0' + (magnitude % 10U));
  p++;
  p = AppendText(p, " %RH");
  *p = '\0';
}

static void SnapshotTime(DateTime *out)
{
  uint32_t primask = App_EnterCritical();

  out->year = g_time.year;
  out->month = g_time.month;
  out->day = g_time.day;
  out->weekday = g_time.weekday;
  out->hour = g_time.hour;
  out->minute = g_time.minute;
  out->second = g_time.second;
  App_ExitCritical(primask);
}

/* ---------------------------------- UI ------------------------------------ */

/**
  * @brief  静态底色与固定文字：上半白底（标题 + 绿色时间条 + 日期），下半蓝底。
  */
static void UI_DrawBase(void)
{
  LCD_FillRect(0U, 0U, LCD_WIDTH, 110U, COLOR_WHITE);
  LCD_FillRect(0U, 110U, LCD_WIDTH, (uint16_t)(LCD_HEIGHT - 110U), COLOR_BLUE);

  LCD_ShowStringCentered(8U, "USART Clock + DHT11 Monitor", COLOR_BLUE, COLOR_WHITE, 1U);
  LCD_FillRect(UI_BAND_X, UI_BAND_Y, UI_BAND_W, UI_BAND_H, COLOR_TIME_BAND);
}

/**
  * @brief  时间行：绿条上重画时分秒，日期行单独重画，避免整屏闪烁。
  */
static void UI_UpdateClock(void)
{
  DateTime dt;
  char time_text[9];
  char date_text[24];

  SnapshotTime(&dt);
  FormatTime(&dt, time_text);
  FormatDate(&dt, date_text);

  LCD_FillRect(UI_BAND_X, UI_BAND_Y, UI_BAND_W, UI_BAND_H, COLOR_TIME_BAND);
  LCD_ShowStringCentered((uint16_t)(UI_BAND_Y + 4U), time_text, COLOR_TIME_TEXT, COLOR_TIME_BAND, 2U);

  LCD_FillRect(0U, 74U, LCD_WIDTH, 24U, COLOR_WHITE);
  LCD_ShowStringCentered(76U, date_text, COLOR_BLACK, COLOR_WHITE, 1U);
}

/**
  * @brief  温湿度：蓝底白字，左对齐大字，与参考版式一致。
  */
static void UI_UpdateEnvironment(void)
{
  char temperature_text[24];
  char humidity_text[24];

  if (g_dht_valid != 0U)
  {
    FormatTemperature(g_temperature_x10, temperature_text);
    FormatHumidity(g_humidity_x10, humidity_text);
  }
  else
  {
    strcpy(temperature_text, "Temp: --.- C");
    strcpy(humidity_text, "Humi: --.- %RH");
  }

  LCD_FillRect(0U, 120U, LCD_WIDTH, 38U, COLOR_BLUE);
  LCD_ShowString(UI_LEFT_MARGIN, 122U, temperature_text, COLOR_WHITE, COLOR_BLUE, 2U);

  LCD_FillRect(0U, 158U, LCD_WIDTH, 38U, COLOR_BLUE);
  LCD_ShowString(UI_LEFT_MARGIN, 160U, humidity_text, COLOR_WHITE, COLOR_BLUE, 2U);
}

/**
  * @brief  底部状态：DHT11 状态 + 采集序号/校时结果，以及上报计数两行小字。
  */
static void UI_UpdateLink(void)
{
  char seq_text[24];
  char line2[40];
  char *p;
  uint16_t color;
  const char *dht_text;
  const char *sync_text;

  if (g_dht_error != 0U)
  {
    dht_text = "ERR";
    color = COLOR_RED;
  }
  else if (g_dht_valid != 0U)
  {
    dht_text = "OK";
    color = COLOR_GREEN;
  }
  else
  {
    dht_text = "WAIT";
    color = COLOR_WHITE;
  }

  switch (Proto_GetSyncState())
  {
    case PROTO_SYNC_OK:      sync_text = "OK";  break;
    case PROTO_SYNC_INVALID: sync_text = "INV"; break;
    default:                 sync_text = "--";  break;
  }

  p = seq_text;
  p = AppendText(p, "SEQ:");
  p = AppendUInt(p, g_env_seq);
  p = AppendText(p, "  SYNC:");
  p = AppendText(p, sync_text);
  *p = '\0';

  p = line2;
  p = AppendText(p, "ENV:");
  p = AppendUInt(p, Proto_GetEnvCount());
  p = AppendText(p, "  ERR:");
  p = AppendUInt(p, Proto_GetErrCount());
  p = AppendText(p, "  ACK:");
  p = AppendUInt(p, Proto_GetAckCount());
  *p = '\0';

  LCD_FillRect(0U, 202U, LCD_WIDTH, 18U, COLOR_BLUE);
  LCD_ShowString(UI_LEFT_MARGIN, 203U, "DHT11:", COLOR_WHITE, COLOR_BLUE, 1U);
  LCD_ShowString((uint16_t)(UI_LEFT_MARGIN + 48U), 203U, dht_text, color, COLOR_BLUE, 1U);
  LCD_ShowString((uint16_t)(UI_LEFT_MARGIN + 96U), 203U, seq_text, COLOR_WHITE, COLOR_BLUE, 1U);

  LCD_FillRect(0U, 220U, LCD_WIDTH, 18U, COLOR_BLUE);
  LCD_ShowString(UI_LEFT_MARGIN, 221U, line2, COLOR_WHITE, COLOR_BLUE, 1U);
}

/* ------------------------------- DHT11 driver ----------------------------- */

static void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t DHT11_CyclesToUs(uint32_t cycles)
{
  return (cycles + 84U) / 168U;
}

static void DHT11_AttachEXTI(void)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Pin = DHT11_DQ_Pin;
  gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(DHT11_DQ_GPIO_Port, &gpio);
}

static void DHT11_DriveLow(void)
{
  GPIO_InitTypeDef gpio = {0};

  HAL_GPIO_WritePin(DHT11_DQ_GPIO_Port, DHT11_DQ_Pin, GPIO_PIN_RESET);
  gpio.Pin = DHT11_DQ_Pin;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(DHT11_DQ_GPIO_Port, &gpio);
}

static void DHT11_Release(void)
{
  HAL_GPIO_WritePin(DHT11_DQ_GPIO_Port, DHT11_DQ_Pin, GPIO_PIN_SET);
  DHT11_AttachEXTI();
}

static uint8_t DHT11_BuildPacket(uint8_t last_bit, uint8_t *data)
{
  uint8_t bits[40];
  uint8_t i;
  uint8_t sum;
  uint8_t valid = 1U;

  for (i = 0U; i < 39U; i++)
  {
    bits[i] = g_dht_bits[i];
  }
  bits[39] = last_bit;

  memset(data, 0, 5U);
  for (i = 0U; i < 40U; i++)
  {
    if (bits[i] != 0U)
    {
      data[i / 8U] |= (uint8_t)(0x80U >> (i % 8U));
    }
  }

  sum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
  if (sum != data[4])
  {
    valid = 0U;
  }
  if ((data[0] > 100U) || (data[1] > 9U) || (data[2] > 60U) || ((data[3] & 0x7FU) > 9U))
  {
    valid = 0U;
  }
  return valid;
}

/**
  * @brief  保存有效读数。注意：只有校验通过才会走到这里，
  *         失败时保留上一次的有效值与时间，不做清零。
  */
static void DHT11_StorePacket(const uint8_t *data)
{
  int16_t temperature;

  g_humidity_x10 = (int16_t)(((uint16_t)data[0] * 10U) + data[1]);
  temperature = (int16_t)(((uint16_t)data[2] * 10U) + (data[3] & 0x7FU));
  if ((data[3] & 0x80U) != 0U)
  {
    temperature = (int16_t)(-temperature);
  }
  g_temperature_x10 = temperature;
  g_dht_valid = 1U;
  g_dht_error = 0U;
  g_dht_dirty = 1U;
  g_report_pending = 1U;
}

static void DHT11_DecodePacket(void)
{
#if (APP_TEST_FORCE_DHT_FAIL != 0)
  g_dht_error = 1U;
  g_dht_dirty = 1U;
  g_report_pending = 1U;
#else
  uint8_t data0[5];
  uint8_t data1[5];

  if (DHT11_BuildPacket(0U, data0) != 0U)
  {
    DHT11_StorePacket(data0);
  }
  else if (DHT11_BuildPacket(1U, data1) != 0U)
  {
    DHT11_StorePacket(data1);
  }
  else
  {
    g_dht_error = 1U;
    g_dht_dirty = 1U;
    g_report_pending = 1U;
  }
#endif
}

static void DHT11_Fail(void)
{
  DHT11_AttachEXTI();
  g_dht_state = DHT_IDLE;
  g_dht_error = 1U;
  g_dht_dirty = 1U;
  g_report_pending = 1U;
  g_dht_next_ms = HAL_GetTick() + DHT_SAMPLE_PERIOD_MS;
}

static void DHT11_EdgeISR(uint8_t level)
{
  uint32_t now = DWT->CYCCNT;
  uint32_t high_us;
  uint8_t bit;

  if (g_dht_state == DHT_IDLE)
  {
    return;
  }

  if (level == 0U)
  {
    if (g_dht_state == DHT_WAIT_RESP_FALL)
    {
      g_dht_fall_tick = now;
      g_dht_state = DHT_WAIT_RESP_RISE;
    }
    else if (g_dht_state == DHT_WAIT_RESP_FALL2)
    {
      g_dht_fall_tick = now;
      g_dht_state = DHT_WAIT_BIT_RISE;
    }
    else if (g_dht_state == DHT_WAIT_BIT_FALL)
    {
      high_us = DHT11_CyclesToUs(now - g_dht_rise_tick);
      bit = (high_us > 40U) ? 1U : 0U;
      if (g_dht_bit_count < 39U)
      {
        g_dht_bits[g_dht_bit_count] = bit;
        g_dht_bit_count++;
      }
      g_dht_fall_tick = now;
      if (g_dht_bit_count >= 39U)
      {
        g_dht_state = DHT_WAIT_LAST_RISE;
      }
      else
      {
        g_dht_state = DHT_WAIT_BIT_RISE;
      }
    }
  }
  else
  {
    if (g_dht_state == DHT_WAIT_RESP_RISE)
    {
      g_dht_rise_tick = now;
      g_dht_state = DHT_WAIT_RESP_FALL2;
    }
    else if (g_dht_state == DHT_WAIT_BIT_RISE)
    {
      g_dht_rise_tick = now;
      g_dht_state = DHT_WAIT_BIT_FALL;
    }
    else if (g_dht_state == DHT_WAIT_LAST_RISE)
    {
      g_dht_rise_tick = now;
      g_dht_complete_tick = now;
      g_dht_state = DHT_WAIT_COMPLETE;
    }
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == DHT11_DQ_Pin)
  {
    uint8_t level = (uint8_t)HAL_GPIO_ReadPin(DHT11_DQ_GPIO_Port, DHT11_DQ_Pin);
    DHT11_EdgeISR(level);
  }
}

static void DHT11_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;

  if (g_dht_state == DHT_IDLE)
  {
    if ((int32_t)(now - g_dht_next_ms) >= 0)
    {
      g_env_seq++;                 /* 新的采集尝试，序号 +1 */
      g_dht_bit_count = 0U;
      g_dht_state = DHT_DRIVE_LOW;
      g_dht_start_ms = now;
      DHT11_DriveLow();
    }
    return;
  }

  if (g_dht_state == DHT_DRIVE_LOW)
  {
    if ((now - g_dht_start_ms) >= 18U)
    {
      DHT11_Release();
      g_dht_release_ms = now;
      g_dht_state = DHT_WAIT_RESP_FALL;
    }
    return;
  }

  if (g_dht_state == DHT_WAIT_COMPLETE)
  {
    if (DHT11_CyclesToUs(DWT->CYCCNT - g_dht_complete_tick) >= 200U)
    {
      DHT11_DecodePacket();
      g_dht_state = DHT_IDLE;
      g_dht_next_ms = HAL_GetTick() + DHT_SAMPLE_PERIOD_MS;
    }
    return;
  }

  elapsed = now - g_dht_release_ms;
  if (elapsed > 10U)
  {
    DHT11_Fail();
  }
}

/* ------------------------------- 校时校验 --------------------------------- */

static uint8_t IsLeapYear(uint16_t year)
{
  return (((year % 4U) == 0U) && (((year % 100U) != 0U) || ((year % 400U) == 0U))) ? 1U : 0U;
}

static uint8_t ValidDateTime(const DateTime *dt)
{
  static const uint8_t days_in_month[12] =
  {
    31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U
  };
  uint8_t max_day;

  if ((dt->year < 2000U) || (dt->year > 2099U) ||
      (dt->month < 1U) || (dt->month > 12U) ||
      (dt->weekday < 1U) || (dt->weekday > 7U) ||
      (dt->hour > 23U) || (dt->minute > 59U) || (dt->second > 59U))
  {
    return 0U;
  }

  max_day = days_in_month[dt->month - 1U];
  if ((dt->month == 2U) && (IsLeapYear(dt->year) != 0U))
  {
    max_day = 29U;
  }
  return ((dt->day >= 1U) && (dt->day <= max_day)) ? 1U : 0U;
}

/**
  * @brief  7 字节日期包：年-2000、月、日、星期、时、分、秒。
  * @retval 1 = 校验通过并已更新软件时钟；0 = 判定为无效包
  */
uint8_t App_OnTimePacket(const uint8_t *packet)
{
  DateTime dt;
  uint32_t primask;

  dt.year = (uint16_t)(2000U + packet[0]);
  dt.month = packet[1];
  dt.day = packet[2];
  dt.weekday = packet[3];
  dt.hour = packet[4];
  dt.minute = packet[5];
  dt.second = packet[6];

  if (ValidDateTime(&dt) == 0U)
  {
    return 0U;
  }

  primask = App_EnterCritical();
  g_time = dt;
  g_clock_dirty = 1U;
  App_ExitCritical(primask);

  return 1U;
}

/* --------------------------- Timer callbacks ------------------------------ */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    /* 1 Hz 软件时钟 */
    g_time.second++;
    if (g_time.second >= 60U)
    {
      g_time.second = 0U;
      g_time.minute++;
      if (g_time.minute >= 60U)
      {
        g_time.minute = 0U;
        g_time.hour++;
        if (g_time.hour >= 24U)
        {
          g_time.hour = 0U;
        }
      }
    }
    g_clock_dirty = 1U;
  }
  else if (htim->Instance == TIM7)
  {
    /* 1 kHz 扫描：低电平位选 + 共阳段码取反 */
    static const uint16_t key_pins[3] =
    {
      KEY_H_Pin, KEY_M_Pin, KEY_S_Pin
    };
    uint8_t digit;
    uint8_t segment;
    uint8_t i;

    /* 按键去抖：每 1 ms 采一次，连续 20 ms 低电平才认定一次按下 */
    for (i = 0U; i < 3U; i++)
    {
      if (HAL_GPIO_ReadPin(KEY_H_GPIO_Port, key_pins[i]) == GPIO_PIN_RESET)
      {
        if (g_key_low_cnt[i] < KEY_DEBOUNCE_CNT)
        {
          g_key_low_cnt[i]++;
          if (g_key_low_cnt[i] == KEY_DEBOUNCE_CNT)
          {
            g_key_press[i] = 1U;
          }
        }
      }
      else
      {
        g_key_low_cnt[i] = 0U;   /* 松手后清零，才能再次触发 */
      }
    }

    switch (g_seg_scan_index)
    {
      case 0U: digit = (uint8_t)(g_time.hour / 10U); break;
      case 1U: digit = (uint8_t)(g_time.hour % 10U); break;
      case 2U: digit = (uint8_t)(g_time.minute / 10U); break;
      case 3U: digit = (uint8_t)(g_time.minute % 10U); break;
      case 4U: digit = (uint8_t)(g_time.second / 10U); break;
      default: digit = (uint8_t)(g_time.second % 10U); break;
    }

    segment = (uint8_t)~seg_code[digit];
    if ((g_seg_scan_index == 1U) || (g_seg_scan_index == 3U))
    {
      segment &= 0x7FU;   /* 第 2、4 位点亮小数点作为分隔符 */
    }

    SEG_ADDR = (uint16_t)(((uint16_t)seg_select[g_seg_scan_index] << 8) | segment);

    g_seg_scan_index++;
    if (g_seg_scan_index >= 6U)
    {
      g_seg_scan_index = 0U;
    }
  }
}

/* -------------------------------- Public API ------------------------------ */

/**
  * @brief  按键调时：PE0 时 +1、PE1 分 +1、PE2 秒 +1，逐级循环。
  * @note   基础版没有 RTC，改的是内存里的软件时钟，断电不保持。
  */
static void Keys_Task(void)
{
  uint32_t primask;

  if ((g_key_press[0] != 0U) || (g_key_press[1] != 0U) || (g_key_press[2] != 0U))
  {
    primask = App_EnterCritical();
    if (g_key_press[0] != 0U)
    {
      g_key_press[0] = 0U;
      g_time.hour = (uint8_t)((g_time.hour + 1U) % 24U);
    }
    else if (g_key_press[1] != 0U)
    {
      g_key_press[1] = 0U;
      g_time.minute = (uint8_t)((g_time.minute + 1U) % 60U);
      g_time.second = 0U;             /* 调分时秒归零，便于对齐整分 */
    }
    else
    {
      g_key_press[2] = 0U;
      g_time.second = (uint8_t)((g_time.second + 1U) % 60U);
    }
    g_clock_dirty = 1U;               /* 让 LCD 立刻跟上 */
    App_ExitCritical(primask);
  }
}

static void App_LoadCompileTime(void)
{
  g_time.hour = (uint8_t)(((__TIME__[0] - '0') * 10U) + (__TIME__[1] - '0'));
  g_time.minute = (uint8_t)(((__TIME__[3] - '0') * 10U) + (__TIME__[4] - '0'));
  g_time.second = (uint8_t)(((__TIME__[6] - '0') * 10U) + (__TIME__[7] - '0'));
  g_clock_dirty = 1U;
}

void App_Init(void)
{
  App_LoadCompileTime();
  DWT_Init();

  LCD_Init();
  UI_DrawBase();
  UI_UpdateClock();
  UI_UpdateEnvironment();
  UI_UpdateLink();

  g_dht_next_ms = HAL_GetTick() + DHT_SAMPLE_PERIOD_MS;   /* 与实验三一致：上电等 2 s 再采 */
  DHT11_AttachEXTI();

  Proto_Init(&huart1);          /* 打开 USART1 接收中断，协议层待命 */

  (void)HAL_TIM_Base_Start_IT(&htim6);
  (void)HAL_TIM_Base_Start_IT(&htim7);
}

void App_Loop(void)
{
  Proto_Poll();     /* 收上位机字节：回 ACK、组 7 字节包、回 TIME/INVALID */
  DHT11_Task();     /* 周期采集 DHT11 */
  Keys_Task();      /* 按键调时 */

  if (g_report_pending != 0U)
  {
    g_report_pending = 0U;
    if (g_dht_error != 0U)
    {
      Proto_ReportErr(g_env_seq);                       /* ERR,DHT11,<seq> */
    }
    else
    {
      Proto_ReportEnv(g_env_seq, g_temperature_x10, g_humidity_x10);
    }
    g_link_dirty = 1U;
  }

  if (g_clock_dirty != 0U)
  {
    g_clock_dirty = 0U;
    UI_UpdateClock();
  }
  if (g_dht_dirty != 0U)
  {
    g_dht_dirty = 0U;
    UI_UpdateEnvironment();
  }
  if (g_link_dirty != 0U)
  {
    g_link_dirty = 0U;
    UI_UpdateLink();
  }
}
