/*!
    \file    gd32f30x_it.c
    \brief   interrupt service routines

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

#include "gd32f30x_it.h"
#include <stdio.h>
#include "ch.h"

static volatile uint32_t fault_sp;

static void fault_dump(const char *name)
{
    uint32_t hfsr = SCB->HFSR;
    uint32_t cfsr = SCB->CFSR;
    uint32_t afsr = *(volatile uint32_t *)(0xE000ED3CUL);
    uint32_t *sp_ptr = (uint32_t *)fault_sp;
    uint32_t stacked_pc = sp_ptr[6];
    uint32_t stacked_lr = sp_ptr[5];

    printf("\r\n=== %s ===\r\n", name);
    printf("  HFSR: 0x%08X  AFSR: 0x%08X\r\n", (unsigned)hfsr, (unsigned)afsr);
    printf("  CFSR: 0x%08X\r\n", (unsigned)cfsr);

    if (cfsr & (1U << 0))
        printf("  MMFSR: IACCVIOL\r\n");
    if (cfsr & (1U << 1))
        printf("  MMFSR: DACCVIOL\r\n");
    if (cfsr & (1U << 3))
        printf("  MMFSR: MUNSTKERR\r\n");
    if (cfsr & (1U << 4))
        printf("  MMFSR: MSTKERR\r\n");
    if (cfsr & (1U << 7))
        printf("  MMFAR: 0x%08X\r\n", (unsigned)SCB->MMFAR);
    if (cfsr & (1U << 8))
        printf("  BFSR:  IBUSERR\r\n");
    if (cfsr & (1U << 9))
        printf("  BFSR:  PRECISERR\r\n");
    if (cfsr & (1U << 10))
        printf("  BFSR:  IMPRECISERR\r\n");
    if (cfsr & (1U << 11))
        printf("  BFSR:  UNSTKERR\r\n");
    if (cfsr & (1U << 12))
        printf("  BFSR:  STKERR\r\n");
    if (cfsr & (1U << 15))
        printf("  BFAR:  0x%08X\r\n", (unsigned)SCB->BFAR);
    if (cfsr & (1U << 16))
        printf("  UFSR:  UNDEFINSTR\r\n");
    if (cfsr & (1U << 17))
        printf("  UFSR:  INVSTATE\r\n");
    if (cfsr & (1U << 18))
        printf("  UFSR:  INVPC\r\n");
    if (cfsr & (1U << 19))
        printf("  UFSR:  NOCP\r\n");
    if (cfsr & (1U << 24))
        printf("  UFSR:  UNALIGNED\r\n");
    if (cfsr & (1U << 25))
        printf("  UFSR:  DIVBYZERO\r\n");

    if (afsr)
    {
        printf("  AFSR: 0x%08X\r\n", (unsigned)afsr);
        if (afsr & (1U << 0))
            printf("  AFSR: AUXFAULT event (AXIM/ITCM/DTCM)\r\n");
        if (afsr & (1U << 1))
            printf("  AFSR: Async fault on TCM (AHB-Lite master)\r\n");
        if (afsr & (1U << 2))
            printf("  AFSR: Sync error on AHB (AHBP)\r\n");
        if (afsr & (1U << 3))
            printf("  AFSR: Sync error on PPB (PPB)\r\n");
    }

    printf("\r\n  ExcFrame @ 0x%08X\r\n", (unsigned)fault_sp);
    printf("  R0:  0x%08X  R1:  0x%08X\r\n", (unsigned)sp_ptr[0], (unsigned)sp_ptr[1]);
    printf("  R2:  0x%08X  R3:  0x%08X\r\n", (unsigned)sp_ptr[2], (unsigned)sp_ptr[3]);
    printf("  R12: 0x%08X  LR:  0x%08X\r\n", (unsigned)sp_ptr[4], (unsigned)stacked_lr);
    printf("  PC:  0x%08X  PSR: 0x%08X\r\n", (unsigned)stacked_pc, (unsigned)sp_ptr[7]);

    printf("\r\n  MSP: 0x%08X  PSP: 0x%08X\r\n",
           (unsigned)__get_MSP(), (unsigned)__get_PSP());

    uint32_t icsr = *(volatile uint32_t *)0xE000ED04UL;
    printf("  ICSR: 0x%08X", (unsigned)icsr);
    if (icsr & 0x000000FFUL)
        printf(" (VECTACTIVE=%lu)", (unsigned long)(icsr & 0x1FFUL));
    printf("\r\n");

    uint32_t shcsr = *(volatile uint32_t *)0xE000ED24UL;
    printf("  SHCSR: 0x%08X\r\n", (unsigned)shcsr);

    printf("\r\n");
    printf("  Code @ PC-8:\r\n");
    const uint16_t *pc_region = (const uint16_t *)((stacked_pc - 8) & ~1U);
    for (int i = 0; i < 8; i++)
    {
        printf("    %08X: %04X %04X\r\n",
               (unsigned)(uintptr_t)(pc_region + i * 2),
               (unsigned)pc_region[i * 2],
               (unsigned)pc_region[i * 2 + 1]);
    }

    printf("  Stack @ SP-16:\r\n");
    const uint32_t *stack_region = (const uint32_t *)((fault_sp - 16) & ~3U);
    for (int i = 0; i < 8; i++)
    {
        printf("    %08X: %08X %08X\r\n",
               (unsigned)(uintptr_t)(stack_region + i * 2),
               (unsigned)stack_region[i * 2],
               (unsigned)stack_region[i * 2 + 1]);
    }

    printf("=== END %s ===\r\n", name);
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4       \n"
        "ite eq           \n"
        "mrseq r0, msp    \n"
        "mrsne r0, psp    \n"
        "ldr r1, =fault_sp\n"
        "str r0, [r1]     \n"
        "b fault_dump_hf  \n");
}

void fault_dump_hf(void)
{
    fault_dump("HARDFAULT");
    while (1)
        ;
}

/*!
    \brief      this function handles NMI exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void NMI_Handler(void)
{
}

/*!
    \brief      this function handles MemManage exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void MemManage_Handler(void)
{
    fault_dump("MEMMANAGE");
    while (1)
        ;
}

/*!
    \brief      this function handles BusFault exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void BusFault_Handler(void)
{
    fault_dump("BUSFAULT");
    while (1)
        ;
}

/*!
    \brief      this function handles UsageFault exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void UsageFault_Handler(void)
{
    fault_dump("USAGEFAULT");
    while (1)
        ;
}

/*!
    \brief      this function handles DebugMon exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void DebugMon_Handler(void)
{
}

/*!
    \brief      this function handles SysTick exception
    \param[in]  none
    \param[out] none
    \retval     none
*/
void SysTick_Handler(void)
{
    CH_IRQ_PROLOGUE();
    chSysLockFromISR();
    chSysTimerHandlerI();
    chSysUnlockFromISR();
    CH_IRQ_EPILOGUE();  // 一定要添加这个，否则高优先级的无法调度
}
