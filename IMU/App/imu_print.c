#include "ch.h"
#include "sensor_fusion_eskf.h"
#include "imu_print.h"
#include "board/board.h"
#include <stdio.h>
#include <string.h>

static uint32_t frame = 0;

void imu_print_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("imu_print");

    printf("frame,roll,pitch,yaw,tilt,alt_m,alt_rel,pres_hpa,temp_c,az_earth,vz,a_bias,"
           "acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z,q0,q1,q2,q3,static,baro_upd,loop_us\r\n");
    fusion_output_t f = {0};
    while (true)
    {
        chThdSleepMilliseconds(100);

        chMtxLock(&g_fusion_mtx);
        memcpy(&f, &g_fusion_out, sizeof(fusion_output_t));
        chMtxUnlock(&g_fusion_mtx);

        // board_print_lock();
        printf("%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.1f,%.3f,%.4f,%.5f\r\n",
               f.roll_deg, f.pitch_deg, f.yaw_deg, f.tilt_deg,
               f.altitude, f.altitude_rel,
               f.pressure_hpa, f.temperature_c,
               f.az_earth, f.vz, f.a_bias);
        // printf("%u,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.1f,%.3f,%.4f,%.5f,"
        //        "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
        //        "%.4f,%.4f,%.4f,%.4f,%d,%d,%u\r\n",
        //        frame,
        //        f.roll_deg, f.pitch_deg, f.yaw_deg, f.tilt_deg,
        //        f.altitude, f.altitude_rel,
        //        f.pressure_hpa, f.temperature_c,
        //        f.az_earth, f.vz, f.a_bias,
        //        f.acc_x, f.acc_y, f.acc_z,
        //        f.gyr_x, f.gyr_y, f.gyr_z,
        //        f.q[0], f.q[1], f.q[2], f.q[3],
        //        f.is_static, f.baro_updated, f.loop_us);
        // board_print_unlock();

        frame++;
    }
}
