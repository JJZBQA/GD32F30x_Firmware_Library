/*!
    \file    main.c
    \brief   main program

    \version 2026-2-6, V3.0.3, firmware for GD32F30x
*/

#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "dsp_test.h"
#include "gd32f303CB_eval.h"

int main(void)
{
    systick_config();
    dwt_init();
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    gd_eval_com_init(EVAL_COM0);

    delay_1ms(500);

    dsp_test_run();

    while (1)
    {
    }
}
