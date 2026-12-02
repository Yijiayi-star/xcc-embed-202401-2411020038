/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    proto.c
  * @brief   实验四 串口文本协议：
  *           上行  ENV,<seq>,<temp>,<humi>,OK  /  ERR,DHT11,<seq>
  *                 ACK,<n>  /  TIME,OK  /  INVALID     每条以 LF 结束
  *           下行  0xFF 探测字节 + 7 字节日期包
  *          - 每收到一个字节回 ACK,<计数>
  *          - 7 字节凑满一组：合法则更新时间并回 TIME,OK，否则回 INVALID
  ******************************************************************************
  */
/* USER CODE END Header */

#include "proto.h"
#include "app.h"
#include "usart.h"
#include "main.h"
#include <string.h>

#define PROTO_RX_RING_SIZE   128U   /* 接收环形缓冲，主循环来不及处理时兜底 */
#define PROTO_PACKET_LEN     7U     /* 日期包固定 7 字节，与旧版一致 */
#define PROTO_PROBE_BYTE     0xFFU  /* 上位机补齐组包边界的探测字节 */

static UART_HandleTypeDef *s_uart = NULL;

static uint8_t s_rx_byte;
static volatile uint8_t  s_rx_ring[PROTO_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

static uint8_t s_frame[PROTO_PACKET_LEN];
static uint8_t s_frame_len = 0U;

static volatile uint16_t s_ack_count = 0U;   /* 已接收字节数，即 ACK 序号 */
static volatile uint32_t s_env_count = 0U;
static volatile uint32_t s_err_count = 0U;
static volatile uint8_t  s_sync_state = PROTO_SYNC_NONE;

/* -------------------------------------------------------------------------- */
/* 发送                                                                        */
/* -------------------------------------------------------------------------- */

/**
  * @brief  阻塞方式发送一段字节。
  * @note   这里直接操作 USART 寄存器，不经过 HAL_UART_Transmit：
  *         HAL 发送会占用 huart 的锁，而接收中断里还要调用
  *         HAL_UART_Receive_IT 重新挂接收，两者抢锁会导致接收悄悄停摆。
  *         USART1 初始化仍由 MX_USART1_UART_Init 完成，这里只是收发数据。
  */
static void Proto_Write(const uint8_t *buf, uint16_t len)
{
  USART_TypeDef *uart = s_uart->Instance;
  uint16_t i;

  for (i = 0U; i < len; i++)
  {
    while ((uart->SR & USART_SR_TXE) == 0U)
    {
    }
    uart->DR = (uint16_t)buf[i];
  }
  while ((uart->SR & USART_SR_TC) == 0U)
  {
  }
}

static char *Proto_PutUInt(char *p, uint32_t value)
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

/* 定点格式，例如 14.2、-3.5、58.0 */
static char *Proto_PutX10(char *p, int16_t value)
{
  uint16_t magnitude;

  if (value < 0)
  {
    *p = '-';
    p++;
    magnitude = (uint16_t)(-value);
  }
  else
  {
    magnitude = (uint16_t)value;
  }

  p = Proto_PutUInt(p, (uint32_t)(magnitude / 10U));
  *p = '.';
  p++;
  *p = (char)('0' + (magnitude % 10U));
  p++;
  return p;
}

void Proto_SendText(const char *text)
{
  Proto_Write((const uint8_t *)text, (uint16_t)strlen(text));
}

static void Proto_SendAck(void)
{
  char line[16];
  char *p = line;

  memcpy(p, "ACK,", 4U);
  p += 4;
  p = Proto_PutUInt(p, (uint32_t)s_ack_count);
  *p = '\n';
  p++;

  Proto_Write((const uint8_t *)line, (uint16_t)(p - line));
}

void Proto_ReportEnv(uint16_t seq, int16_t temp_x10, int16_t humi_x10)
{
  char line[48];
  char *p = line;

  memcpy(p, "ENV,", 4U);
  p += 4;
  p = Proto_PutUInt(p, (uint32_t)seq);
  *p = ',';
  p++;
  p = Proto_PutX10(p, temp_x10);
  *p = ',';
  p++;
  p = Proto_PutX10(p, humi_x10);
  memcpy(p, ",OK\n", 4U);
  p += 4;

  Proto_Write((const uint8_t *)line, (uint16_t)(p - line));
  s_env_count++;
}

void Proto_ReportErr(uint16_t seq)
{
  char line[24];
  char *p = line;

  memcpy(p, "ERR,DHT11,", 10U);
  p += 10;
  p = Proto_PutUInt(p, (uint32_t)seq);
  *p = '\n';
  p++;

  Proto_Write((const uint8_t *)line, (uint16_t)(p - line));
  s_err_count++;
}

/* -------------------------------------------------------------------------- */
/* 接收与组包                                                                  */
/* -------------------------------------------------------------------------- */

/**
  * @brief  处理接收环形缓冲中的字节。
  * @note   组包规则：7 字节为一组，凑满即判定。
  *         探测用的 0xFF 字节必然判定失败 -> 回 INVALID 并清零组包指针，
  *         所以无论之前错位多少字节，一组 7 字节之后就重新对齐，
  *         上位机随后发送的真实日期包一定能落在正确的边界上。
  */
void Proto_Poll(void)
{
  while (s_rx_tail != s_rx_head)
  {
    uint8_t byte = s_rx_ring[s_rx_tail];
    uint8_t applied;

    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % PROTO_RX_RING_SIZE);

    if (s_ack_count < 0xFFFFU)
    {
      s_ack_count++;
    }
    Proto_SendAck();

    /* 串口助手手工敲的回车换行不参与组包，但仍计入 ACK 序号 */
    if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n'))
    {
      continue;
    }

    s_frame[s_frame_len] = byte;
    s_frame_len++;

    if (s_frame_len >= PROTO_PACKET_LEN)
    {
      s_frame_len = 0U;

      applied = 0U;
      if (s_frame[0] != PROTO_PROBE_BYTE)
      {
        applied = App_OnTimePacket(s_frame);
      }

      if (applied != 0U)
      {
        s_sync_state = PROTO_SYNC_OK;
        Proto_SendText("TIME,OK\n");
      }
      else
      {
        s_sync_state = PROTO_SYNC_INVALID;
        Proto_SendText("INVALID\n");
      }
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint16_t next_head = (uint16_t)((s_rx_head + 1U) % PROTO_RX_RING_SIZE);

    if (next_head != s_rx_tail)
    {
      s_rx_ring[s_rx_head] = s_rx_byte;
      s_rx_head = next_head;
    }
    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    /* 溢出/噪声/帧错误后重新挂接收，USB 拔插不影响本地显示与采集 */
    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1U);
  }
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

void Proto_Init(UART_HandleTypeDef *uart)
{
  s_uart = uart;
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_frame_len = 0U;
  s_ack_count = 0U;
  s_env_count = 0U;
  s_err_count = 0U;
  s_sync_state = PROTO_SYNC_NONE;

  (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1U);
}

uint16_t Proto_GetAckCount(void)
{
  return s_ack_count;
}

uint32_t Proto_GetEnvCount(void)
{
  return s_env_count;
}

uint32_t Proto_GetErrCount(void)
{
  return s_err_count;
}

uint8_t Proto_GetSyncState(void)
{
  return s_sync_state;
}
