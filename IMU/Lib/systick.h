#ifndef SYS_TICK_H
#define SYS_TICK_H

#include <stdint.h>

void systick_config(void);
void delay_1ms(uint32_t count);
uint32_t systick_get_ms(void);

extern volatile uint32_t g_sys_tick_ms;

#endif
