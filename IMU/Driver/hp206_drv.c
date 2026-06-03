#include "hp206_drv.h"
#include "systick.h"

void HP206_soft_reset(void)
{
    i2c_write_single(HP20X_ADDRESSCMD, HP20X_SOFT_RST);
    delay_1ms(30);
}

void HP206_AnalogCalibrate(void)
{
    i2c_write_single(HP20X_ADDRESSCMD, HP20X_ANA_CAL);
    delay_1ms(1);
}

void Hp206ReadPressureTemperature(double *Pressure, double *Altitude, double *Temp)
{
    uint8_t Osr_Cfg = HP20X_CONVERT_OSR1024;
    uint8_t DataBuf[6];
    long Hp206_Temp;
    long Hp206_Pressure;
    long Hp206_Altitude;

    if (i2c_write_single(HP20X_ADDRESSCMD, (HP20X_WR_CONVERT_CMD | Osr_Cfg)) == 1)
    {
        delay_1ms(74);

        i2c_write_single(HP20X_ADDRESSCMD, HP20X_READ_PT);
        i2c_read(HP20X_ADDRESSCMD, DataBuf, 6);

        Hp206_Temp = DataBuf[0];
        Hp206_Temp <<= 8;
        Hp206_Temp |= DataBuf[1];
        Hp206_Temp <<= 8;
        Hp206_Temp |= DataBuf[2];
        if (Hp206_Temp > 0x7FFFFF)
            Hp206_Temp = Hp206_Temp - 16777216;
        *Temp = (double)Hp206_Temp / 100.0;

        Hp206_Pressure = DataBuf[3];
        Hp206_Pressure <<= 8;
        Hp206_Pressure |= DataBuf[4];
        Hp206_Pressure <<= 8;
        Hp206_Pressure |= DataBuf[5];
        *Pressure = (double)Hp206_Pressure / 100.0;

        i2c_write_single(HP20X_ADDRESSCMD, HP20X_READ_A);
        i2c_read(HP20X_ADDRESSCMD, DataBuf, 3);

        Hp206_Altitude = DataBuf[0];
        Hp206_Altitude <<= 8;
        Hp206_Altitude |= DataBuf[1];
        Hp206_Altitude <<= 8;
        Hp206_Altitude |= DataBuf[2];
        if (Hp206_Altitude > 0x7FFFFF)
            Hp206_Altitude = Hp206_Altitude - 16777216;
        *Altitude = (double)Hp206_Altitude / 100.0;
    }
}
void Hp206_ReadHighRes(double *Pressure, double *Altitude, double *Temp)
{
    uint8_t DataBuf[6];
    long raw;

    i2c_write_single(HP20X_ADDRESSCMD, HP20X_READ_PT);
    i2c_read(HP20X_ADDRESSCMD, DataBuf, 6);

    raw = (long)DataBuf[0] << 16 | (long)DataBuf[1] << 8 | DataBuf[2];
    if (raw > 0x7FFFFF)
        raw -= 16777216;
    *Temp = (double)raw / 100.0;

    raw = (long)DataBuf[3] << 16 | (long)DataBuf[4] << 8 | DataBuf[5];
    *Pressure = (double)raw / 100.0;

    i2c_write_single(HP20X_ADDRESSCMD, HP20X_READ_A);
    i2c_read(HP20X_ADDRESSCMD, DataBuf, 3);

    raw = (long)DataBuf[0] << 16 | (long)DataBuf[1] << 8 | DataBuf[2];
    if (raw > 0x7FFFFF)
        raw -= 16777216;
    *Altitude = (double)raw / 100.0;
}
