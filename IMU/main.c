/*!
    \file    main.c
    \brief   main program

    \version 2026-2-6, V3.0.3, firmware for GD32F30x
*/

#include "gd32f30x.h"
#include "systick.h"
#include "core_debug.h"
#include "gd32f303CB_eval.h"
#include <stdio.h>

int main(void)
{
    systick_config();
    dwt_init();
    gd_eval_com_init(EVAL_COM0);

    printf("\r\n=== BMP280 App ===\r\n");

    while (1)
    {

    }
}
