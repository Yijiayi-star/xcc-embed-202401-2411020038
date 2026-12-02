#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 软件时钟：weekday 采用 1=Monday ... 7=Sunday */
typedef struct
{
  uint16_t year;
  uint8_t  month;
  uint8_t  day;
  uint8_t  weekday;
  uint8_t  hour;
  uint8_t  minute;
  uint8_t  second;
} DateTime;

void App_Init(void);
void App_Loop(void);

/* 供 proto 模块在收齐 7 字节日期包后调用，返回 1 表示校验通过并已更新时钟 */
uint8_t App_OnTimePacket(const uint8_t *packet);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
