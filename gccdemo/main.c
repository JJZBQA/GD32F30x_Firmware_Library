/*!
    \file    main.c
    \brief   led spark with systick, USART print and key example

    \version 2026-2-6, V3.0.3, firmware for GD32F30x
*/

/*
    Copyright (c) 2025, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/

#include "gd32f30x.h"
#include "systick.h"
#include <stdio.h>
#include "main.h"
#include "gd32f303CB_eval.h"

void led_spark(void)
{
    static __IO uint32_t timingdelaylocal = 0U;

    if (timingdelaylocal) {
        if (timingdelaylocal < 500U) {
            gd_eval_led_on(USER_LED);
        } else {
            gd_eval_led_off(USER_LED);
        }
        timingdelaylocal--;
    } else {
        timingdelaylocal = 1000U;
    }
}

int _write(int file, char *ptr, int len)
{
    for (int i = 0; i < len; i++) {
        usart_data_transmit(EVAL_COM0, (uint8_t)ptr[i]);
        while (RESET == usart_flag_get(EVAL_COM0, USART_FLAG_TBE));
    }
    return len;
}

int main(void)
{
    systick_config();
    gd_eval_led_init(USER_LED);
    gd_eval_com_init(EVAL_COM0);
    gd_eval_key_init(KEY_WAKEUP, KEY_MODE_GPIO);

    printf("\r\nGCC demo for GD32F303CBT6\r\n");
    printf("CK_SYS=%lu CK_AHB=%lu CK_APB1=%lu CK_APB2=%lu\r\n",
           rcu_clock_freq_get(CK_SYS), rcu_clock_freq_get(CK_AHB),
           rcu_clock_freq_get(CK_APB1), rcu_clock_freq_get(CK_APB2));

    uint32_t counter = 0;

    while (1) {
        led_spark();
        printf("Counter = %lu, CK_SYS = %lu Hz\r\n", counter++, rcu_clock_freq_get(CK_SYS));
        delay_1ms(500U);
        if (RESET == gd_eval_key_state_get(KEY_WAKEUP)) {
            gd_eval_led_on(USER_LED);
            delay_1ms(200U);
            gd_eval_led_off(USER_LED);
        }
    }
}
