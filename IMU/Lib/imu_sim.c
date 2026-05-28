#include "cmd/imu.h"
#include <stdlib.h>

void imu10_read(imu10_t *p)
{
    p->ax = (float)rand() / (float)RAND_MAX * 4.0f - 2.0f;
    p->ay = (float)rand() / (float)RAND_MAX * 4.0f - 2.0f;
    p->az = (float)rand() / (float)RAND_MAX * 4.0f + 8.0f;
    p->gx = (float)rand() / (float)RAND_MAX * 200.0f - 100.0f;
    p->gy = (float)rand() / (float)RAND_MAX * 200.0f - 100.0f;
    p->gz = (float)rand() / (float)RAND_MAX * 200.0f - 100.0f;
    p->mx = (float)rand() / (float)RAND_MAX * 100.0f + 20.0f;
    p->my = (float)rand() / (float)RAND_MAX * 100.0f - 50.0f;
    p->mz = (float)rand() / (float)RAND_MAX * 100.0f + 20.0f;
    p->pressure = (float)rand() / (float)RAND_MAX * 10.0f + 1008.0f;
}
