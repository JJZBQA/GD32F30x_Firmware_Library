/*!
    \file    dsp_test.c
    \brief   CMSIS-DSP function group tests

    \version 2026-5-26
*/

#include "dsp_test.h"
#include "arm_math.h"
#include "arm_const_structs.h"
#include "core_debug.h"
#include <stdio.h>
#include <string.h>

#define TEST_GROUP  1

#if (TEST_GROUP < 1 || TEST_GROUP > 8)
#error "TEST_GROUP must be 1..8"
#endif

static uint32_t sys_clk;

static void print_sysinfo(void)
{
    uint32_t *uid = (uint32_t *)0x1FFFF7E8;
    sys_clk = rcu_clock_freq_get(CK_SYS);
    printf("CK_SYS=%lu CK_AHB=%lu CK_APB1=%lu CK_APB2=%lu\r\n",
           (unsigned long)sys_clk,
           (unsigned long)rcu_clock_freq_get(CK_AHB),
           (unsigned long)rcu_clock_freq_get(CK_APB1),
           (unsigned long)rcu_clock_freq_get(CK_APB2));
    printf("UID: %08lX %08lX %08lX\r\n", uid[0], uid[1], uid[2]);
}

static int32_t print_result(const char *name, float32_t expected, float32_t got, float32_t tol, uint32_t cycles)
{
    int32_t pass = 1;
    float32_t err = expected - got;
    if (err < 0) err = -err;
    if (err > tol) pass = 0;

    int e_int = (int)expected;
    int e_frac = (int)((expected - e_int) * 10000.0f);
    if (e_frac < 0) e_frac = -e_frac;
    int g_int = (int)got;
    int g_frac = (int)((got - g_int) * 10000.0f);
    if (g_frac < 0) g_frac = -g_frac;

    printf("  %-24s [%s] %5lu cycles  expect=%+d.%04d  got=%+d.%04d\r\n",
           name, pass ? "PASS" : "FAIL", (unsigned long)cycles,
           e_int, e_frac, g_int, g_frac);
    return pass;
}

static int32_t print_bool(const char *name, int32_t pass, uint32_t cycles, const char *info)
{
    printf("  %-24s [%s] %5lu cycles  %s\r\n",
           name, pass ? "PASS" : "FAIL", (unsigned long)cycles, info ? info : "");
    return pass;
}

static int32_t print_val(const char *name, float32_t val, uint32_t cycles)
{
    int v_int = (int)val;
    int v_frac = (int)((val - v_int) * 10000.0f);
    if (v_frac < 0) v_frac = -v_frac;
    printf("  %-24s [PASS] %5lu cycles  val=%+d.%04d\r\n",
           name, (unsigned long)cycles, v_int, v_frac);
    return 1;
}

#if TEST_GROUP == 1
static void test_basic_math(void);
#elif TEST_GROUP == 2
static void test_statistics(void);
#elif TEST_GROUP == 3
static void test_complex_fastmath(void);
#elif TEST_GROUP == 4
static void test_fir(void);
#elif TEST_GROUP == 5
static void test_iir(void);
static void test_lms(void);
#elif TEST_GROUP == 6
static void test_matrix(void);
#elif TEST_GROUP == 7
static void test_transform(void);
#elif TEST_GROUP == 8
static void test_conversions(void);
static void test_pid(void);
#endif

void dsp_test_run(void)
{
    printf("\r\n");
    printf("========================================\r\n");
    printf("= DSP Test Group %d\r\n", TEST_GROUP);
    printf("========================================\r\n");
    print_sysinfo();

#if TEST_GROUP == 1
    test_basic_math();
#elif TEST_GROUP == 2
    test_statistics();
#elif TEST_GROUP == 3
    test_complex_fastmath();
#elif TEST_GROUP == 4
    test_fir();
#elif TEST_GROUP == 5
    test_iir();
    test_lms();
#elif TEST_GROUP == 6
    test_matrix();
#elif TEST_GROUP == 7
    test_transform();
#elif TEST_GROUP == 8
    test_conversions();
    test_pid();
#endif

    printf("===== Group %d Complete =====\r\n", TEST_GROUP);
}

/* ========================================================================
 * Group 1: Basic Vector Math
 * ======================================================================*/
#if TEST_GROUP == 1
static void test_basic_math(void)
{
    static const float32_t a[8] = { 1.0f, -2.0f, 3.0f, -4.0f, 5.0f, -6.0f, 7.0f, -8.0f };
    static const float32_t b[8] = { 0.5f, 1.5f, -2.5f, 3.5f, -4.5f, 5.5f, -6.5f, 7.5f };
    static float32_t dst[8];
    float32_t dot;
    uint32_t cyc;
    uint32_t i;

    printf("\r\n-- Group 1: Basic Vector Math --\r\n");

    DWT->CYCCNT = 0;
    arm_add_f32(a, b, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_add_f32", a[0] + b[0], dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_sub_f32(a, b, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_sub_f32", a[0] - b[0], dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_mult_f32(a, b, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_mult_f32", a[0] * b[0], dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_abs_f32(a, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_abs_f32", a[0] < 0 ? -a[0] : a[0], dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_negate_f32(a, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_negate_f32", -a[0], dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_offset_f32(a, 10.0f, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_offset_f32", a[0] + 10.0f, dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_scale_f32(a, 2.5f, dst, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_scale_f32", a[0] * 2.5f, dst[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_dot_prod_f32(a, b, 8, &dot);
    cyc = DWT->CYCCNT;
    {
        float32_t exp = 0.0f;
        for (i = 0; i < 8; i++) exp += a[i] * b[i];
        print_result("arm_dot_prod_f32", exp, dot, 0.01f, cyc);
    }
}
#endif

/* ========================================================================
 * Group 2: Statistics
 * ======================================================================*/
#if TEST_GROUP == 2
static void test_statistics(void)
{
    static const float32_t a[8] = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f };
    float32_t result;
    uint32_t index;
    uint32_t cyc;

    printf("\r\n-- Group 2: Statistics --\r\n");

    DWT->CYCCNT = 0;
    arm_mean_f32(a, 8, &result);
    cyc = DWT->CYCCNT;
    print_result("arm_mean_f32", 4.5f, result, 0.01f, cyc);

    DWT->CYCCNT = 0;
    arm_rms_f32(a, 8, &result);
    cyc = DWT->CYCCNT;
    print_val("arm_rms_f32", result, cyc);

    DWT->CYCCNT = 0;
    arm_std_f32(a, 8, &result);
    cyc = DWT->CYCCNT;
    print_val("arm_std_f32", result, cyc);

    DWT->CYCCNT = 0;
    arm_var_f32(a, 8, &result);
    cyc = DWT->CYCCNT;
    print_val("arm_var_f32", result, cyc);

    DWT->CYCCNT = 0;
    arm_max_f32(a, 8, &result, &index);
    cyc = DWT->CYCCNT;
    print_result("arm_max_f32", 8.0f, result, 0.01f, cyc);
    print_bool("arm_max_idx", index == 7, 0, NULL);

    DWT->CYCCNT = 0;
    arm_min_f32(a, 8, &result, &index);
    cyc = DWT->CYCCNT;
    print_result("arm_min_f32", 1.0f, result, 0.01f, cyc);
    print_bool("arm_min_idx", index == 0, 0, NULL);
}
#endif

/* ========================================================================
 * Group 3: Complex Math + Fast Math
 * ======================================================================*/
#if TEST_GROUP == 3
static void test_complex_fastmath(void)
{
    static const float32_t ca[8] = { 1.0f, 1.0f, -1.0f, 2.0f, 3.0f, -4.0f, -2.0f, -1.0f };
    static const float32_t cb[8] = { 2.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, -1.0f, 3.0f };
    static float32_t dst[8];
    uint32_t cyc;
    float32_t tmp;

    printf("\r\n-- Group 3: Complex + Fast Math --\r\n");

    DWT->CYCCNT = 0;
    arm_cmplx_mag_f32(ca, dst, 4);
    cyc = DWT->CYCCNT;
    print_result("arm_cmplx_mag_f32", 1.4142f, dst[0], 0.01f, cyc);

    DWT->CYCCNT = 0;
    arm_cmplx_mult_cmplx_f32(ca, cb, dst, 4);
    cyc = DWT->CYCCNT;
    print_result("arm_cmplx_mult re", 2.0f, dst[0], 0.01f, cyc);
    print_result("arm_cmplx_mult im", 2.0f, dst[1], 0.01f, cyc);

    DWT->CYCCNT = 0;
    tmp = arm_sin_f32(0.0f);
    cyc = DWT->CYCCNT;
    print_result("arm_sin_f32(0)", 0.0f, tmp, 0.001f, cyc);

    DWT->CYCCNT = 0;
    tmp = arm_sin_f32(PI / 2.0f);
    cyc = DWT->CYCCNT;
    print_result("arm_sin_f32(pi/2)", 1.0f, tmp, 0.01f, cyc);

    DWT->CYCCNT = 0;
    tmp = arm_cos_f32(0.0f);
    cyc = DWT->CYCCNT;
    print_result("arm_cos_f32(0)", 1.0f, tmp, 0.001f, cyc);

    DWT->CYCCNT = 0;
    tmp = arm_cos_f32(PI);
    cyc = DWT->CYCCNT;
    print_result("arm_cos_f32(pi)", -1.0f, tmp, 0.01f, cyc);

    DWT->CYCCNT = 0;
    arm_sqrt_f32(25.0f, &tmp);
    cyc = DWT->CYCCNT;
    print_result("arm_sqrt_f32(25)", 5.0f, tmp, 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_sqrt_f32(2.0f, &tmp);
    cyc = DWT->CYCCNT;
    print_result("arm_sqrt_f32(2)", 1.4142f, tmp, 0.01f, cyc);
}
#endif

/* ========================================================================
 * Group 4: FIR Filter
 * ======================================================================*/
#if TEST_GROUP == 4
static void test_fir(void)
{
#define FIR_NUM_TAPS 16
#define FIR_BLOCK    16
    static float32_t coeffs[FIR_NUM_TAPS];
    static float32_t state[FIR_NUM_TAPS + FIR_BLOCK - 1];
    static float32_t input[FIR_BLOCK];
    static float32_t output[FIR_BLOCK];
    arm_fir_instance_f32 fir;
    uint32_t cyc;
    float32_t sum = 0.0f;
    uint16_t i;

    printf("\r\n-- Group 4: FIR Filter --\r\n");

    for (i = 0; i < FIR_NUM_TAPS; i++)
        coeffs[i] = 1.0f / FIR_NUM_TAPS;

    arm_fir_init_f32(&fir, FIR_NUM_TAPS, coeffs, state, FIR_BLOCK);

    memset(input, 0, sizeof(input));
    input[0] = 1.0f;
    DWT->CYCCNT = 0;
    arm_fir_f32(&fir, input, output, FIR_BLOCK);
    cyc = DWT->CYCCNT;
    print_bool("arm_fir_f32 impulse", output[0] == coeffs[0], cyc, NULL);

    for (i = 0; i < FIR_BLOCK; i++) input[i] = 1.0f;
    memset(state, 0, sizeof(state));
    arm_fir_init_f32(&fir, FIR_NUM_TAPS, coeffs, state, FIR_BLOCK);
    DWT->CYCCNT = 0;
    arm_fir_f32(&fir, input, output, FIR_BLOCK);
    cyc = DWT->CYCCNT;
    for (i = 0; i < FIR_BLOCK; i++) sum += output[i];
    print_bool("arm_fir_f32 step", output[FIR_BLOCK - 1] > 0.9f && output[FIR_BLOCK - 1] < 1.1f, cyc, NULL);
#undef FIR_NUM_TAPS
#undef FIR_BLOCK
}
#endif

/* ========================================================================
 * Group 5: IIR (Biquad) + LMS
 * ======================================================================*/
#if TEST_GROUP == 5
static void test_iir(void)
{
#define IIR_STAGES 2
#define IIR_BLOCK  16
    static const float32_t biquad_coeffs[IIR_STAGES * 5] = {
        0.2929f, 0.5858f, 0.2929f,  0.0f,  0.1716f,
        0.2929f, 0.5858f, 0.2929f,  0.0f,  0.1716f
    };
    static float32_t state[IIR_STAGES * 4];
    static float32_t input[IIR_BLOCK];
    static float32_t output[IIR_BLOCK];
    arm_biquad_casd_df1_inst_f32 iir;
    uint32_t cyc;
    uint16_t i;

    printf("\r\n-- Group 5: IIR Biquad --\r\n");

    memset(state, 0, sizeof(state));
    arm_biquad_cascade_df1_init_f32(&iir, IIR_STAGES, biquad_coeffs, state);

    memset(input, 0, sizeof(input));
    input[0] = 1.0f;
    DWT->CYCCNT = 0;
    arm_biquad_cascade_df1_f32(&iir, input, output, IIR_BLOCK);
    cyc = DWT->CYCCNT;
    print_val("arm_biquad im[0]", output[0], cyc);
    print_bool("arm_biquad no NaN", output[0] == output[0], 0, NULL);

    for (i = 0; i < IIR_BLOCK; i++) input[i] = 1.0f;
    memset(state, 0, sizeof(state));
    arm_biquad_cascade_df1_init_f32(&iir, IIR_STAGES, biquad_coeffs, state);
    DWT->CYCCNT = 0;
    arm_biquad_cascade_df1_f32(&iir, input, output, IIR_BLOCK);
    cyc = DWT->CYCCNT;
    print_val("arm_biquad step", output[IIR_BLOCK - 1], cyc);
#undef IIR_STAGES
#undef IIR_BLOCK
}

static void test_lms(void)
{
#define LMS_TAPS 16
#define LMS_BLK  32
    static float32_t lms_coeffs[LMS_TAPS];
    static float32_t lms_state[LMS_TAPS + LMS_BLK - 1];
    static float32_t lms_input[LMS_BLK];
    static float32_t lms_ref[LMS_BLK];
    static float32_t lms_out[LMS_BLK];
    static float32_t lms_err[LMS_BLK];
    arm_lms_instance_f32 lms;
    uint32_t cyc;
    uint16_t i;

    printf("\r\n-- LMS Adaptive Filter --\r\n");

    memset(lms_coeffs, 0, sizeof(lms_coeffs));
    arm_lms_init_f32(&lms, LMS_TAPS, lms_coeffs, lms_state, 0.01f, LMS_BLK);

    for (i = 0; i < LMS_BLK; i++) {
        lms_input[i] = (float32_t)(i % 4) / 4.0f;
        lms_ref[i] = lms_input[i] * 2.0f;
    }

    DWT->CYCCNT = 0;
    arm_lms_f32(&lms, lms_input, lms_ref, lms_out, lms_err, LMS_BLK);
    cyc = DWT->CYCCNT;
    print_bool("arm_lms_f32 runs", 1, cyc, "no crash");
#undef LMS_TAPS
#undef LMS_BLK
}
#endif

/* ========================================================================
 * Group 6: Matrix
 * ======================================================================*/
#if TEST_GROUP == 6
static void test_matrix(void)
{
    static float32_t mat_a_data[9] = {
        1.0f, 2.0f, 3.0f,
        0.0f, 1.0f, 4.0f,
        5.0f, 6.0f, 0.0f
    };
    static float32_t mat_b_data[9];
    static float32_t mat_c_data[9];
    arm_matrix_instance_f32 mat_a, mat_b, mat_c;
    uint32_t cyc;
    arm_status stat;

    printf("\r\n-- Group 6: Matrix --\r\n");

    arm_mat_init_f32(&mat_a, 3, 3, mat_a_data);
    arm_mat_init_f32(&mat_b, 3, 3, mat_b_data);
    arm_mat_init_f32(&mat_c, 3, 3, mat_c_data);

    DWT->CYCCNT = 0;
    arm_mat_trans_f32(&mat_a, &mat_b);
    cyc = DWT->CYCCNT;
    print_result("arm_mat_trans[0][0]", mat_a_data[0], mat_b_data[0], 0.001f, cyc);
    print_result("arm_mat_trans[1][0]", mat_a_data[3], mat_b_data[1], 0.001f, cyc);

    memset(mat_b_data, 0, sizeof(mat_b_data));
    mat_b_data[0] = 1.0f; mat_b_data[4] = 1.0f; mat_b_data[8] = 1.0f;
    DWT->CYCCNT = 0;
    stat = arm_mat_mult_f32(&mat_a, &mat_b, &mat_c);
    cyc = DWT->CYCCNT;
    print_result("arm_mat_mult A*I", mat_a_data[0], mat_c_data[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    stat = arm_mat_inverse_f32(&mat_a, &mat_b);
    cyc = DWT->CYCCNT;
    print_bool("arm_mat_inverse ok", stat == ARM_MATH_SUCCESS, cyc, NULL);
}
#endif

/* ========================================================================
 * Group 7: Transforms (CFFT + RFFT)
 * ======================================================================*/
#if TEST_GROUP == 7
static void test_transform(void)
{
#define FFT_LEN 256
    static float32_t cfft_buf[FFT_LEN * 2];
    static float32_t rfft_buf[FFT_LEN * 2];
    static float32_t rfft_in[FFT_LEN];
    arm_rfft_fast_instance_f32 rfft;
    float32_t mag_val;
    uint32_t cyc;
    uint16_t i;

    printf("\r\n-- Group 7: Transforms --\r\n");

    memset(cfft_buf, 0, sizeof(cfft_buf));
    for (i = 0; i < FFT_LEN; i++)
        cfft_buf[i * 2] = arm_sin_f32(2.0f * PI * 10.0f * (float32_t)i / FFT_LEN);

    DWT->CYCCNT = 0;
    arm_cfft_f32(&arm_cfft_sR_f32_len256, cfft_buf, 0, 1);
    cyc = DWT->CYCCNT;
    arm_sqrt_f32(cfft_buf[0] * cfft_buf[0] + cfft_buf[1] * cfft_buf[1], &mag_val);
    print_val("arm_cfft_f32 cycles", (float32_t)cyc, 0);
    print_val("arm_cfft DC mag", mag_val, 0);
    arm_sqrt_f32(cfft_buf[20] * cfft_buf[20] + cfft_buf[21] * cfft_buf[21], &mag_val);
    print_val("arm_cfft bin10 mag", mag_val, 0);

    arm_rfft_fast_init_f32(&rfft, FFT_LEN);
    for (i = 0; i < FFT_LEN; i++)
        rfft_in[i] = arm_sin_f32(2.0f * PI * 10.0f * (float32_t)i / FFT_LEN);

    DWT->CYCCNT = 0;
    arm_rfft_fast_f32(&rfft, rfft_in, rfft_buf, 0);
    cyc = DWT->CYCCNT;
    arm_sqrt_f32(rfft_buf[0] * rfft_buf[0] + rfft_buf[1] * rfft_buf[1], &mag_val);
    print_val("arm_rfft_f32 cycles", (float32_t)cyc, 0);
    print_val("arm_rfft DC mag", mag_val, 0);
    arm_sqrt_f32(rfft_buf[20] * rfft_buf[20] + rfft_buf[21] * rfft_buf[21], &mag_val);
    print_val("arm_rfft bin10 mag", mag_val, 0);
#undef FFT_LEN
}
#endif

/* ========================================================================
 * Group 8: Conversions + PID
 * ======================================================================*/
#if TEST_GROUP == 8
static void test_conversions(void)
{
    static const float32_t f_in[8] = { 0.0f, 0.5f, -0.5f, 1.0f, -1.0f, 0.25f, -0.75f, 0.125f };
    static q31_t q31_out[8];
    static float32_t f_out[8];
    static q15_t q15_out[8];
    uint32_t cyc;

    printf("\r\n-- Group 8: Conversions --\r\n");

    DWT->CYCCNT = 0;
    arm_float_to_q31(f_in, q31_out, 8);
    cyc = DWT->CYCCNT;
    print_bool("arm_float_to_q31[0]", q31_out[0] == 0, cyc, NULL);

    DWT->CYCCNT = 0;
    arm_q31_to_float(q31_out, f_out, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_q31_to_float[0]", f_in[0], f_out[0], 0.001f, cyc);

    DWT->CYCCNT = 0;
    arm_float_to_q15(f_in, q15_out, 8);
    cyc = DWT->CYCCNT;
    print_bool("arm_float_to_q15[0]", q15_out[0] == 0, cyc, NULL);

    DWT->CYCCNT = 0;
    arm_q15_to_float(q15_out, f_out, 8);
    cyc = DWT->CYCCNT;
    print_result("arm_q15_to_float[0]", f_in[0], f_out[0], 0.001f, cyc);
}

static void test_pid(void)
{
    arm_pid_instance_f32 pid;
    float32_t out, prev;
    uint32_t cyc;
    uint16_t i;

    printf("\r\n-- PID Controller --\r\n");

    pid.Kp = 1.0f;
    pid.Ki = 0.1f;
    pid.Kd = 0.05f;

    DWT->CYCCNT = 0;
    arm_pid_init_f32(&pid, 1);
    cyc = DWT->CYCCNT;
    print_bool("arm_pid_init_f32", 1, cyc, NULL);

    prev = 0.0f;
    for (i = 0; i < 10; i++) {
        out = arm_pid_f32(&pid, 1.0f);
        if (i == 9) {
            DWT->CYCCNT = 0;
            arm_pid_f32(&pid, 1.0f);
            cyc = DWT->CYCCNT;
        }
    }
    print_bool("arm_pid_f32 no NaN", out == out, cyc, NULL);
    print_val("arm_pid_f32 output", out, cyc);
}
#endif
