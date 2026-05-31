#include "gd32f30x.h"
#include "systick.h"
#include <stdio.h>
#include "main.h"
#include "gd32f303CB_eval.h"
#include "hw_i2c.h"
#include "hp206_i2c.h"
#include "hp206_drv.h"
#include "bmp280.h"
#include "altitude.h"

int _write(int file, char *ptr, int len)
{
    for (int i = 0; i < len; i++) {
        usart_data_transmit(EVAL_COM0, (uint8_t)ptr[i]);
        while (RESET == usart_flag_get(EVAL_COM0, USART_FLAG_TBE));
    }
    return len;
}

static void bmp280_delay(u16 ms)
{
    delay_1ms(ms);
}

int main(void)
{
    systick_config();
    gd_eval_com_init(EVAL_COM0);
    gd_eval_led_init(USER_LED);

    printf("\r\n========================================\r\n");
    printf("  BMP280(I2C0) + HP206W(I2C1) Reader\r\n");
    printf("  I2C0: PB6=SCL  PB7=SDA @ 400kHz\r\n");
    printf("  I2C1: PB10=SCL PB11=SDA @ 400kHz\r\n");
    printf("========================================\r\n\r\n");

    /* --- I2C0 scan --- */
    hw_i2c_init();
    uint8_t found[128];
    uint8_t count = 0;
    hw_i2c_scan(found, &count);

    printf("--- I2C0 Scan ---\r\n");
    if (count == 0) {
        printf("  No devices\r\n");
    } else {
        printf("  Found %d:", count);
        for (uint8_t i = 0; i < count; i++) printf(" 0x%02X", found[i]);
        printf("\r\n");
    }
    printf("----------------\r\n");

    /* --- HP206W on I2C1 (PB10/PB11, bit-bang) --- */
    i2c_io_init();
    uint8_t hp206w_ok = 0;
    if (i2c_write_single(HP20X_ADDRESSCMD, HP20X_SOFT_RST)) {
        delay_1ms(30);
        hp206w_ok = 1;
        printf("[HP206W] found on I2C1 (PB10/PB11)\r\n");
    } else {
        printf("[HP206W] not found on I2C1\r\n");
    }
    printf("\r\n");

    /* --- BMP280 init (I2C0) --- */
    uint8_t bmp280_addr = 0;
    for (uint8_t i = 0; i < count; i++) {
        uint8_t chip_id;
        if (hw_i2c_bus_read(found[i], 0xD0, &chip_id, 1) == 0 && chip_id == 0x58) {
            bmp280_addr = found[i];
            break;
        }
    }

    struct bmp280_t bmp280_dev;
    uint8_t bmp280_ok = 0;
    if (bmp280_addr) {
        bmp280_dev.dev_addr = bmp280_addr;
        bmp280_dev.bus_write = hw_i2c_bus_write;
        bmp280_dev.bus_read = hw_i2c_bus_read;
        bmp280_dev.delay_msec = bmp280_delay;
        if (bmp280_init(&bmp280_dev) == 0) {
            bmp280_set_work_mode(BMP280_STANDARD_RESOLUTION_MODE);
            bmp280_set_power_mode(BMP280_NORMAL_MODE);
            printf("[BMP280] 0x%02X on I2C0, init OK\r\n", bmp280_addr);
            bmp280_ok = 1;
        } else {
            printf("[BMP280] init FAIL\r\n");
        }
    } else {
        printf("[BMP280] not found\r\n");
    }

    printf("\r\n");
    delay_1ms(100);

    if (bmp280_ok) printf("  BMP280: T(C)  P(hPa) Alt(m)");
    if (hp206w_ok) printf("  | HP206W: T(C)  P(hPa) Alt(m)");
    printf("\r\n");

    uint32_t last_print = 0;
    uint8_t led_state = 0;

    while (1) {
        uint32_t now = systick_get_ms();
        if (now - last_print >= 1000) {
            last_print = now;
            led_state = !led_state;
            if (led_state) gd_eval_led_on(USER_LED);
            else gd_eval_led_off(USER_LED);

            if (bmp280_ok) {
                s32 t_raw;
                u32 p_raw;
                if (bmp280_read_pressure_temperature(&p_raw, &t_raw) == 0) {
                    float tc = (float)t_raw / 100.0f;
                    float ph = (float)p_raw / 100.0f;
                    float am = altitude_abs(ph);
                    printf("  BMP280: %5.1f %7.1f %5.1f", tc, ph, am);
                } else {
                    printf("  BMP280: FAIL");
                }
            }

            if (hp206w_ok) {
                double hp, ha, ht;
                Hp206ReadPressureTemperature(&hp, &ha, &ht);
                printf("  | HP206W: %5.1f %7.1f %5.1f\r\n", ht, hp, ha);
            } else {
                printf("\r\n");
            }
        }
        delay_1ms(50);
    }
}