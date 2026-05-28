#include "app_led.h"
#include "arm_math.h"

#define PWM_RES       100
#define BREATH_PERIOD 400

static uint8_t breath_lut[BREATH_PERIOD];
static volatile uint8_t pwm_cnt;
static volatile uint16_t breath_tick;

static void breath_lut_init(void)
{
    uint16_t i;
    for (i = 0; i < BREATH_PERIOD; i++)
    {
        float v = (1.0f - arm_cos_f32(2.0f * PI * i / BREATH_PERIOD)) * 0.5f;
        breath_lut[i] = (uint8_t)(v * (PWM_RES - 1) + 0.5f);
    }
}

void TIMER3_IRQHandler(void)
{
    if (timer_interrupt_flag_get(TIMER3, TIMER_INT_FLAG_UP))
    {
        timer_interrupt_flag_clear(TIMER3, TIMER_INT_FLAG_UP);

        pwm_cnt++;
        if (pwm_cnt >= PWM_RES)
        {
            pwm_cnt = 0;
            breath_tick++;
            if (breath_tick >= BREATH_PERIOD)
                breath_tick = 0;
        }

        if (pwm_cnt < breath_lut[breath_tick])
        {
            gpio_bit_reset(GPIOC, GPIO_PIN_13);
        }
        else
        {
            gpio_bit_set(GPIOC, GPIO_PIN_13);
        }
    }
}

void app_led_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOC);
    gpio_init(GPIOC, GPIO_MODE_OUT_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_13);
    gpio_bit_set(GPIOC, GPIO_PIN_13);

    breath_lut_init();

    rcu_periph_clock_enable(RCU_TIMER3);
    timer_prescaler_config(TIMER3, 12000 - 1, TIMER_PSC_RELOAD_NOW);
    timer_autoreload_value_config(TIMER3, PWM_RES - 1);
    timer_interrupt_flag_clear(TIMER3, TIMER_INT_FLAG_UP);
    timer_interrupt_enable(TIMER3, TIMER_INT_UP);
    nvic_irq_enable(TIMER3_IRQn, 1, 0);
    timer_enable(TIMER3);
}
