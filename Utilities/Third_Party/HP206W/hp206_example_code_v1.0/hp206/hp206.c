#include "hp206.h"


/**************************** 
*名称：HP206_soft_reset
*功能：对hp206发送软复位指令
*参数：无
*返回：无
*****************************/
void HP206_soft_reset(void)
{
	 i2c_write_single(HP20X_ADDRESSCMD,HP20X_SOFT_RST);			//0xec,0x06----进行软件复位
	 rt_thread_mdelay(30); //延时20MS  thread误差+10
}

/**************************** 
*名称：Hp206ReadPressureTemperature
*功能：获取气压、海拔、温度数据
*参数：Press--气压值
*			 Altitude--海拔
*			 Temp--温度
*返回：无
*****************************/
void Hp206ReadPressureTemperature(double *Hp206Pressure,double *Hp206Altitude,double *Hp206Temp)
{
	uint8_t Osr_Cfg = HP20X_CONVERT_OSR1024;																								//0x08
  
	uint8_t DataBuf[6];
	long Hp206_Temp;
	long Hp206_Pressure;
	long Hp206_Altitude;
	
  if(i2c_write_single(HP20X_ADDRESSCMD,(HP20X_WR_CONVERT_CMD|Osr_Cfg)) == 1)				//0x40 | 0x08 = 0x48----010: fixed; 010: OSR = 1024; 00: sensor pressure and temperature channel;
	{
		rt_thread_mdelay(74);		//延时64MS 具体可以根据OSR值调整  thread误差+10
		
		i2c_write_single(HP20X_ADDRESSCMD,HP20X_READ_PT);																//命令：0x10----读取温度和压力数据
		
		i2c_read(HP20X_ADDRESSCMD,DataBuf,6);																					//读取6个字节数据：3个字节的温度数据和3个字节的压力数据
		
		Hp206_Temp = DataBuf[0];																															//将3个字节的温度数据整合成24位的温度数据
		Hp206_Temp <<= 8;
		Hp206_Temp |= DataBuf[1];
		Hp206_Temp <<= 8;
		Hp206_Temp |= DataBuf[2];
		
		if(Hp206_Temp > 0x7FFFFF)																														//判断是否负值
			Hp206_Temp = Hp206_Temp - 16777216;
		
		*Hp206Temp = (double)Hp206_Temp / 100;																							//计算温度数据
		
		Hp206_Pressure = DataBuf[3];																													//将3个字节的压力数据整合成24位的压力数据
		Hp206_Pressure <<= 8;
		Hp206_Pressure |= DataBuf[4];
		Hp206_Pressure <<= 8;
		Hp206_Pressure |= DataBuf[5];
		
		*Hp206Pressure = (double)Hp206_Pressure / 100;																			//计算压力数据
		
		i2c_write_single(HP20X_ADDRESSCMD,HP20X_READ_A);																//命令：0x31----读取高度数据
		
		i2c_read(HP20X_ADDRESSCMD,DataBuf,3);																					//读取3个字节数据：3个字节的高度数据
		
		Hp206_Altitude = DataBuf[0];																													//将3个字节的高度数据整合成24位的高度数据
		Hp206_Altitude <<= 8;
		Hp206_Altitude |= DataBuf[1];
		Hp206_Altitude <<= 8;
		Hp206_Altitude |= DataBuf[2];
		
		if(Hp206_Altitude > 0x7FFFFF)																												//判断是否负值
			Hp206_Altitude = Hp206_Altitude - 16777216;
		
		*Hp206Altitude = (double)Hp206_Altitude / 100;																			//计算高度数据
	}
}












