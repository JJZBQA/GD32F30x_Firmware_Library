#include "timer5.h"
#include "gd32f30x.h"
#include "ch.h"

semaphore_t fusion_timer_sem;

void timer5_init(void)
{
    chSemObjectInit(&fusion_timer_sem, 0);

    rcu_periph_clock_enable(RCU_TIMER5);
    timer_deinit(TIMER5);

    timer_parameter_struct cfg;
    timer_struct_para_init(&cfg);
    cfg.prescaler = (600 ) - 1;
    cfg.period = 499;
    timer_init(TIMER5, &cfg);

    nvic_irq_enable(TIMER5_IRQn, 4, 0);
    timer_interrupt_enable(TIMER5, TIMER_INT_UP);
    timer_enable(TIMER5);
}

void TIMER5_IRQHandler(void)
{
    CH_IRQ_PROLOGUE();
    chSysLockFromISR();
    if (timer_interrupt_flag_get(TIMER5, TIMER_INT_FLAG_UP))
    {
        timer_interrupt_flag_clear(TIMER5, TIMER_INT_FLAG_UP);
        chSemSignalI(&fusion_timer_sem);
    }
    chSysUnlockFromISR();
    CH_IRQ_EPILOGUE();
}
