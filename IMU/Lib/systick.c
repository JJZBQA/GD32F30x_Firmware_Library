#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "ch.h"

volatile uint32_t g_sys_tick_ms = 0;

void systick_config(void)
{
    // 配置SysTick中断为1ms,优先级最低,确保在其他中断中被调用
    if (SysTick_Config(SystemCoreClock / 1000U))
    {
        while (1)
        {
        }
    }
}

void delay_1ms(uint32_t count)
{
    uint64_t end = dwt_timestamp_us() + (uint64_t)count * 1000ULL;
    while (dwt_timestamp_us() < end)
    {
    }
}

uint32_t systick_get_ms(void)
{
    return g_sys_tick_ms;
}
