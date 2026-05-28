#ifndef _HP206_H_
#define _HP206_H_
#include "i2c.h"

#define HP20X_SOFT_RST    0x06
#define HP20X_ADDRESSCMD  0xec      		//CSB PIN = 1£¨∏ﬂµÁ∆Ω
#define HP20XX_RDY      	0x8d

#define HP20X_READ_P      0x30      		//read_p command
#define HP20X_READ_A      0x31      		//read_a command
#define HP20X_READ_T      0x32      		//read_t command
#define HP20X_READ_PT   	0x10      		//read_pt command
#define HP20X_READ_AT   	0x11      		//read_at command

#define HP20X_WR_CONVERT_CMD   0x40
#define HP20X_CONVERT_OSR4096  0<<2
#define HP20X_CONVERT_OSR2048  1<<2
#define HP20X_CONVERT_OSR1024  2<<2			//0x08
#define HP20X_CONVERT_OSR512   3<<2
#define HP20X_CONVERT_OSR256   4<<2
#define HP20X_CONVERT_OSR128   5<<2

void HP206_soft_reset(void);
extern void Hp206ReadPressureTemperature(double *Hp206Pressure,double *Hp206Altitude,double *Hp206Temp);

#endif
