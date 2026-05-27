#ifndef IMU_H
#define IMU_H

#include "gd32f30x.h"

typedef struct __attribute__((packed)) {
    float ax, ay, az;
    float gx, gy, gz;
    float mx, my, mz;
    float pressure;
} imu10_t;

void imu10_read(imu10_t *p);

#endif
