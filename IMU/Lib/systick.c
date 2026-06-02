#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "ch.h"

volatile uint32_t g_sys_tick_ms = 0;

void systick_config(void)
{
    if (SysTick_Config(SystemCoreClock / 1000U)) {
        while (1) { }
    }
    NVIC_SetPriority(SysTick_IRQn, 0x00U);
}

void delay_1ms(uint32_t count)
{
    uint64_t end = dwt_timestamp_us() + (uint64_t)count * 1000ULL;
    while (dwt_timestamp_us() < end) {}
}

uint32_t systick_get_ms(void)
{
    return g_sys_tick_ms;
}
