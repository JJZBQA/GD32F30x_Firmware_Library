#include "dsp_test.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "arm_math.h"

static uint32_t sys_clk;

#define RTT_BUF_SIZE 1024
static char rtt_buf[RTT_BUF_SIZE];

typedef struct
{
    const char *sName;
    char *pBuffer;
    unsigned SizeOfBuffer;
    unsigned WrOff;
    unsigned RdOff;
    unsigned Flags;
} rtt_buffer_up_t;

typedef struct
{
    char acID[16];
    int MaxNumUpBuffers;
    int MaxNumDownBuffers;
    rtt_buffer_up_t aUp[1];
} rtt_cb_t;

static rtt_cb_t rtt_cb;

static void rtt_init(void)
{
    memcpy(rtt_cb.acID, "SEGGER RTT", 16);
    rtt_cb.MaxNumUpBuffers = 1;
    rtt_cb.MaxNumDownBuffers = 0;
    rtt_cb.aUp[0].sName = "Terminal";
    rtt_cb.aUp[0].pBuffer = rtt_buf;
    rtt_cb.aUp[0].SizeOfBuffer = RTT_BUF_SIZE;
    rtt_cb.aUp[0].WrOff = 0;
    rtt_cb.aUp[0].RdOff = 0;
    rtt_cb.aUp[0].Flags = 0;
    memset(rtt_buf, 0, RTT_BUF_SIZE);
}

static void rtt_write(const char *s, int len)
{
    rtt_buffer_up_t *up = &rtt_cb.aUp[0];
    int i;
    for (i = 0; i < len; i++)
    {
        up->pBuffer[up->WrOff] = s[i];
        up->WrOff++;
        if (up->WrOff >= up->SizeOfBuffer)
            up->WrOff = 0;
        if (up->WrOff == up->RdOff)
        {
            up->RdOff++;
            if (up->RdOff >= up->SizeOfBuffer)
                up->RdOff = 0;
        }
    }
}

static void rtt_printf(const char *fmt, ...)
{
    char buf[128];
    va_list args;
    int len;
    va_start(args, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len > 0 && len < sizeof(buf))
    {
        rtt_write(buf, len);
    }
}

#define FFT_SIZE 1024
static float32_t fft_input[FFT_SIZE * 2];

static void fft_benchmark(void)
{
    arm_cfft_radix4_instance_f32 s;
    uint32_t cycles;
    float32_t t, time_us;
    uint16_t i;

    for (i = 0; i < FFT_SIZE; i++)
    {
        t = (float32_t)i / FFT_SIZE;
        fft_input[i * 2] = arm_sin_f32(2.0f * PI * 50.0f * t) + arm_sin_f32(2.0f * PI * 120.0f * t);
        fft_input[i * 2 + 1] = 0.0f;
    }

    arm_cfft_radix4_init_f32(&s, FFT_SIZE, 0, 1);
    DWT->CYCCNT = 0;
    arm_cfft_radix4_f32(&s, fft_input);
    cycles = DWT->CYCCNT;

    time_us = (float32_t)cycles * 1000000.0f / (float32_t)sys_clk;

    printf("\r\n\r\n===== FFT%d Benchmark =====", FFT_SIZE);
    rtt_printf("\r\n===== FFT%d Benchmark =====", FFT_SIZE);
    printf("\r\nCycles: %lu  Time: %.2f us  (CK_SYS=%lu Hz)",
           (unsigned long)cycles, time_us, (unsigned long)sys_clk);
    rtt_printf("\r\nCycles: %lu  Time: %.2f us",
               (unsigned long)cycles, time_us);

    printf("\r\nBin  0 (DC):     %.2f", sqrtf(fft_input[0] * fft_input[0] + fft_input[1] * fft_input[1]));
    printf("\r\nBin 50 (50Hz):   %.2f", sqrtf(fft_input[100] * fft_input[100] + fft_input[101] * fft_input[101]));
    printf("\r\nBin120 (120Hz):  %.2f", sqrtf(fft_input[240] * fft_input[240] + fft_input[241] * fft_input[241]));
    printf("\r\n==========================\r\n");
    rtt_printf("\r\n==========================\r\n");
}

#define CONV_N 1024
#define CONV_M 64
#define CONV_LEN (CONV_N + CONV_M - 1)
static float32_t conv_sig[CONV_N];
static float32_t conv_ker[CONV_M];
static float32_t conv_out[CONV_LEN];

static void conv_benchmark(void)
{
    uint32_t cycles;
    float32_t fc = 0.1f, sum = 0.0f, time_us;
    uint16_t i;
    int16_t n;

    for (n = 0; n < CONV_M; n++)
    {
        float32_t x = (float32_t)(n - (CONV_M - 1) / 2);
        float32_t w = 0.54f - 0.46f * arm_cos_f32(2.0f * PI * (float32_t)n / (CONV_M - 1));
        conv_ker[n] = (x == 0.0f) ? (2.0f * fc) : (arm_sin_f32(2.0f * PI * fc * x) / (PI * x));
        conv_ker[n] *= w;
        sum += conv_ker[n];
    }
    for (n = 0; n < CONV_M; n++)
        conv_ker[n] /= sum;

    for (i = 0; i < CONV_N; i++)
    {
        float32_t t = (float32_t)i / CONV_N;
        conv_sig[i] = arm_sin_f32(2.0f * PI * 50.0f * t) + arm_sin_f32(2.0f * PI * 120.0f * t);
    }

    DWT->CYCCNT = 0;
    arm_conv_f32(conv_sig, CONV_N, conv_ker, CONV_M, conv_out);
    cycles = DWT->CYCCNT;

    time_us = (float32_t)cycles * 1000000.0f / (float32_t)sys_clk;

    printf("\r\n\r\n===== Convolution Benchmark =====");
    rtt_printf("\r\n===== Convolution Benchmark =====");
    printf("\r\nSignal=%d  Kernel=%d  Output=%d", CONV_N, CONV_M, CONV_LEN);
    rtt_printf("\r\nSignal=%d  Kernel=%d  Output=%d", CONV_N, CONV_M, CONV_LEN);
    printf("\r\nKernel: sinc(%d taps, fc=0.1) + Hamming", CONV_M);
    printf("\r\nCycles: %lu  Time: %.2f us  (CK_SYS=%lu Hz)",
           (unsigned long)cycles, time_us, (unsigned long)sys_clk);
    rtt_printf("\r\nCycles: %lu  Time: %.2f us", (unsigned long)cycles, time_us);
    printf("\r\nout[0]=%.2f  out[511]=%.2f  out[1023]=%.2f  out[1086]=%.2f",
           conv_out[0], conv_out[CONV_LEN / 2 - 1], conv_out[CONV_LEN - CONV_M], conv_out[CONV_LEN - 1]);
    printf("\r\n================================");
    rtt_printf("\r\n================================\r\n");
}

static void sys_clk_info(void)
{
    sys_clk = rcu_clock_freq_get(CK_SYS);
    printf("\r\nCK_SYS=%d, CK_AHB=%d, CK_APB1=%d, CK_APB2=%d",
           sys_clk,
           rcu_clock_freq_get(CK_AHB),
           rcu_clock_freq_get(CK_APB1),
           rcu_clock_freq_get(CK_APB2));
    rtt_printf("\r\nCK_SYS=%d, CK_AHB=%d, CK_APB1=%d, CK_APB2=%d",
               sys_clk,
               rcu_clock_freq_get(CK_AHB),
               rcu_clock_freq_get(CK_APB1),
               rcu_clock_freq_get(CK_APB2));
    uint32_t *uid = (uint32_t *)0x1FFFF7E8;
    printf("\r\nMCU UID: %08X %08X %08X", uid[0], uid[1], uid[2]);
    rtt_printf("\r\nMCU UID: %08X %08X %08X\r\n", uid[0], uid[1], uid[2]);
}

void dsp_test_run(void)
{
    rtt_init();
    sys_clk_info();

    fft_benchmark();
    conv_benchmark();
}
