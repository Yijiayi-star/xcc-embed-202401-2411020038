#ifndef __PROTO_H
#define __PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f4xx_hal.h"

/* 校时结果，用于本地 LCD 提示 */
#define PROTO_SYNC_NONE     0U
#define PROTO_SYNC_OK       1U
#define PROTO_SYNC_INVALID  2U

void Proto_Init(UART_HandleTypeDef *uart);
void Proto_Poll(void);

/* 上行：一次有效测量 -> ENV,<seq>,<temp>,<humi>,OK */
void Proto_ReportEnv(uint16_t seq, int16_t temp_x10, int16_t humi_x10);

/* 上行：一次失败测量 -> ERR,DHT11,<seq> */
void Proto_ReportErr(uint16_t seq);

/* 上行：ACK,<n> / TIME,OK / INVALID 等以 LF 结尾的文本行 */
void Proto_SendText(const char *text);

uint16_t Proto_GetAckCount(void);
uint32_t Proto_GetEnvCount(void);
uint32_t Proto_GetErrCount(void);
uint8_t  Proto_GetSyncState(void);

#ifdef __cplusplus
}
#endif

#endif /* __PROTO_H */
