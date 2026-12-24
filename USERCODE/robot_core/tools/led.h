#ifndef _LED_H
#define _LED_H
#ifdef __cplusplus
extern "C" {
#endif
#include "drv_conf.h"
#include HAL_INCLUDE

void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b);
void RGB_loop(uint32_t tim_freq, float s, uint8_t mode);
#ifdef __cplusplus
}
#endif
#endif // !_LED_H
