#pragma once
#include "gd32f30x.h"

#define HP206W_ADDR      0x76

void    hp206w_init(void);
uint8_t hp206w_read(double *pressure, double *altitude, double *temp);