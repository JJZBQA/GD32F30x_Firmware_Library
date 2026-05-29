#include "core_debug.h"
#include "systick.h"

void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0;
}

uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

uint64_t dwt_timestamp_us(void)
{
    uint32_t cyccnt = DWT->CYCCNT;
    uint32_t ms = g_sys_tick_ms;
    return (uint64_t)ms * 1000ULL + (uint64_t)(cyccnt / DWT_CYCCNT_PER_US);
}
