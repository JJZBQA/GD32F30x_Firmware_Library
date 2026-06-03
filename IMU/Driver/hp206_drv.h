#ifndef _HP206_DRV_H_
#define _HP206_DRV_H_

#include "hp206_i2c.h"

#define HP20X_SOFT_RST          0x06
#define HP20X_ANA_CAL          0x28
#define HP20X_ADDRESSCMD        0xEC       /* 0x76 << 1, CSB=1 */
#define HP20XX_RDY              0x8D

#define HP20X_READ_P            0x30
#define HP20X_READ_A            0x31
#define HP20X_READ_T            0x32
#define HP20X_READ_PT           0x10
#define HP20X_READ_AT           0x11

#define HP20X_WR_CONVERT_CMD    0x40
#define HP20X_CONVERT_OSR4096   0<<2
#define HP20X_CONVERT_OSR2048   1<<2
#define HP20X_CONVERT_OSR1024   2<<2
#define HP20X_CONVERT_OSR512    3<<2
#define HP20X_CONVERT_OSR256    4<<2
#define HP20X_CONVERT_OSR128    5<<2

void HP206_soft_reset(void);
void Hp206ReadPressureTemperature(double *Pressure, double *Altitude, double *Temp);
void Hp206_ReadHighRes(double *Pressure, double *Altitude, double *Temp);
void HP206_AnalogCalibrate(void);

#endif
