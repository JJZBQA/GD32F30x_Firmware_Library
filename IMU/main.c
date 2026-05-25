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
#include "gd32f307c_eval.h"

/*!
    \brief      toggle the led every 500ms
    \param[in]  none
    \param[out] none
    \retval     none
*/
void led_spark(void)
{
    static __IO uint32_t timingdelaylocal = 0U;

    if (timingdelaylocal)
    {

        if (timingdelaylocal < 500U)
        {
            gd_eval_led_on(LED2);
        }
        else
        {
            gd_eval_led_off(LED2);
        }

        timingdelaylocal--;
    }
    else
    {
        timingdelaylocal = 1000U;
    }
}

#include "arm_math.h"

#define TEST_LENGTH_SAMPLES 128
#define BLOCK_SIZE 32
#define NUM_TAPS 29 // 滤波器阶数

float32_t firStateF32[BLOCK_SIZE + NUM_TAPS - 1];
float32_t firCoeffs32[NUM_TAPS] = {
    // 低通滤波器系数（用 MATLAB 设计或者工具生成）
    -0.0018225,
    -0.0020044,
    -0.0025646,
    -0.0034096,
    -0.0043805,
    -0.0052606,
    -0.0058011,
    -0.0057597,
    -0.0049423,
    -0.0032411,
    -0.0006619,
    0.0026589,
    0.0063856,
    0.0100596,
    0.0131443,
    0.0151514,
    0.0157337,
    0.0147794,
    0.0124584,
    0.0092063,
    0.0056446,
    0.0025086,
    0.0005416,
    -0.0003489,
    0.0000000,
    0.0014912,
    0.0047432,
    0.0100912,
    0.0175578,
};

float32_t input[TEST_LENGTH_SAMPLES];
float32_t output[TEST_LENGTH_SAMPLES];

// FIR系数（Q15格式，范围-32768~32767，代表-1~1）
const q15_t firCoeffsQ15[NUM_TAPS] = {
    327, 655, 983, 1311, 1638,
    1966, 2294, 2621, 2294, 1966,
    1638, 1311, 983, 655, 327};

q15_t firStateQ15[TEST_LENGTH_SAMPLES + NUM_TAPS - 1];
q15_t inputQ15[TEST_LENGTH_SAMPLES];
q15_t outputQ15[TEST_LENGTH_SAMPLES];

/*!
    \brief      main function
    \param[in]  none
    \param[out] none
    \retval     none
*/

int main(void)
{
#ifdef __FIRMWARE_VERSION_DEFINE
    uint32_t fw_ver = 0U;
#endif

    /* configure systick */
    systick_config();
    /* initialize the LEDs, USART and key */
    gd_eval_led_init(LED2);
    gd_eval_led_init(LED3);
    gd_eval_led_init(LED4);
    gd_eval_com_init(EVAL_COM0);
    gd_eval_key_init(KEY_WAKEUP, KEY_MODE_GPIO);

    /* print out the clock frequency of system, AHB, APB1 and APB2 */
    printf("\r\nCK_SYS is %d", rcu_clock_freq_get(CK_SYS));
    printf("\r\nCK_AHB is %d", rcu_clock_freq_get(CK_AHB));
    printf("\r\nCK_APB1 is %d", rcu_clock_freq_get(CK_APB1));
    printf("\r\nCK_APB2 is %d", rcu_clock_freq_get(CK_APB2));
#ifdef __FIRMWARE_VERSION_DEFINE
    fw_ver = gd32f30x_firmware_version_get();
    /* print firmware version */
    printf("\r\nGD32F30x series firmware version: V%d.%d.%d", (uint8_t)(fw_ver >> 24U), (uint8_t)(fw_ver >> 16U), (uint8_t)(fw_ver >> 8U));
#endif /* __FIRMWARE_VERSION_DEFINE */

    while (1)
    {
        if (RESET == gd_eval_key_state_get(KEY_WAKEUP))
        {
            gd_eval_led_on(LED3);
            delay_1ms(500U);
            gd_eval_led_off(LED3);
            gd_eval_led_toggle(LED4);
        }
    }
}
