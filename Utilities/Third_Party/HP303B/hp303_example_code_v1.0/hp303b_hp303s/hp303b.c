#include "hp303b.h"

volatile	long 		Hp303b_C0;			//12-bit
volatile	long 		Hp303b_C1;			//12-bit
volatile	double 	Hp303b_C00;			//20-bit
volatile	double 	Hp303b_C10;			//20-bit
volatile	double 	Hp303b_C01;			//16-bit
volatile	double 	Hp303b_C11;			//16-bit
volatile	double 	Hp303b_C20;			//16-bit
volatile	double 	Hp303b_C21;			//16-bit
volatile	double 	Hp303b_C30;			//16-bit

#define KP 1040384
#define KT 253952


/**************************** 
*名称：HP303B_ReadCalData
*功能：读取校准数据
*参数：无
*返回：无
*****************************/
void HP303B_ReadCalData(void)
{
  uint8_t DataBuf[18];
	long a = 0;
	
	if(i2c_burst_read(0xee, 0x10, DataBuf, 18) == 1)				//读取C0,C1,C00,C10,C01,C11,C20,C21,C30寄存器的数据，一共18个字节
	{
		a = DataBuf[0];																							//组合C0寄存器的数据，一共12位；
		a  <<= 4;
		a |= (DataBuf[1]>>4);
		Hp303b_C0 = a;
		
		if(Hp303b_C0 > 2047)																				//判断是否负值
			Hp303b_C0 = Hp303b_C0 - 4096;
		
		a = 0;																											//组合C1寄存器的数据，一共12位；
		a = DataBuf[1]&0x0f;
		a <<= 8;
		a |= DataBuf[2];
		Hp303b_C1 = a;
		
		if(Hp303b_C1 > 2047)																				//判断是否负值
			Hp303b_C1 = Hp303b_C1 - 4096;
		
		a = 0;																											//组合C00寄存器的数据，一共20位；
		a = DataBuf[3]<<8;
		a |= DataBuf[4];
		a <<= 8;
		a |= DataBuf[5];
		a >>= 4;
		Hp303b_C00 = a;
		
		if(Hp303b_C00 > 524287)																			//判断是否负值
			Hp303b_C00 = Hp303b_C00 - 1048576;
		
		a = 0;																											//组合C10寄存器的数据，一共20位；
		a = DataBuf[5]&0x0f;
		a <<= 8;
		a |= DataBuf[6];
		a <<= 8;
		a |= DataBuf[7];
		Hp303b_C10 = a;
		
		if(Hp303b_C10 > 524287)																			//判断是否负值
			Hp303b_C10 = Hp303b_C10 - 1048576;
		
		a = 0;																											//组合C01寄存器的数据，一共16位；
		a = DataBuf[8]<<8;
		a |= DataBuf[9];  
		Hp303b_C01 = a;
		
		if(Hp303b_C01 > 32767)																			//判断是否负值
			Hp303b_C01 = Hp303b_C01 - 65536;
		
		a = 0;																											//组合C11寄存器的数据，一共16位；
		a = DataBuf[10]<<8;
		a |= DataBuf[11];
		Hp303b_C11 = a;
		
		if(Hp303b_C11 > 32767)																			//判断是否负值
			Hp303b_C11 = Hp303b_C11 - 65536;
		
		a = 0;																											//组合C20寄存器的数据，一共16位；
		a = DataBuf[12]<<8;
		a |= DataBuf[13];
		Hp303b_C20 = a;
		
		if(Hp303b_C20 > 32767)																			//判断是否负值
			Hp303b_C20 = Hp303b_C20 - 65536;
		
		a = 0;																											//组合C21寄存器的数据，一共16位；
		a = DataBuf[14]<<8;
		a |= DataBuf[15];
		Hp303b_C21 = a;
		
		if(Hp303b_C21 > 32767)																			//判断是否负值
			Hp303b_C21 = Hp303b_C21 - 65536;
		
		a = 0;																											//组合C30寄存器的数据，一共16位；
		a = DataBuf[16]<<8;
		a |= DataBuf[17];
		Hp303b_C30 = a;
		
		if(Hp303b_C30 > 32767)																			//判断是否负值
			Hp303b_C30 = Hp303b_C30 - 65536;
	}
}


/**************************** 
*名称：HP303B_Get_Data_Press_Temp_Altitude
*功能：读取hp303 获取气压、海拔、温度数据
*参数：Press--气压值
*			 Altitude--海拔
*			 Temp--温度
*返回：无
*****************************/
void HP303B_Get_Data_Press_Temp_Altitude(double *Press, double *Altitude, double *Temp)
{
	//读ID
	uint8_t ID[4];
	uint8_t  ptr[1];
  uint8_t  ptr1[3];
	uint8_t  ptr2[3];
	
	long 		i 								= 0;
	
	double 	Traw_sc 					= 0;
	double 	Hp303bTemperature = 0;
	double 	Tempe							= 0;
	
	double Praw_sc						= 0;
	double Hp303bPressure			= 0;
	double Pres								= 0;
	
	HP303B_ReadCalData();
	
	if(i2c_burst_read(0xee, 0x25, ID, 4) == 1)													//读取芯片ID（0x25,0x26,0x27,0x28），一共4个字节；
	{
		ptr[0]=0x76;
		i2c_burst_write(0xee,0x06,ptr,1);																	//PRS_CFG=0 111 0110; 111----128 measurements pr. sec. 0110----64 times (High Precision).
																																						//过采样率为64次，对应的KP值是1040384；
		ptr[0]=0xB4;
		i2c_burst_write(0xee,0x07,ptr,1);																	//TMP_CFG=1 011 0100; 011----8 measurements pr. sec. 0100----16 times.
																																						//过采样率为16次，对应的KT值是253952；
		ptr[0]=0x0C;
		i2c_burst_write(0xee,0x09,ptr,1);																	//CFG_REG=0000 1100; 1----Temperature result right in data register. 1----Pressure result right in data register.
		
		ptr[0]=0x07;
		if(i2c_burst_write(0xee,0x08,ptr,1) == 1)													//MEAS_CFG=0000 0111; 111----(Background Mode) Continous pressure and temperature measurement.
		{
			do
			{
				if(i2c_burst_read(0xee, 0x08, ptr, 1) == 0)
					break;
			}
			while((ptr[0] & 0x30) != 0x30);																				//MEAS_CFG=0011 0000; 1----Temperature measurement ready. 1----Pressure measurement ready.
		}																																				//说明温度测量和压力测量已经完成
		
		if(i2c_burst_read(0xee, 0x03, ptr1, 3) == 1)											//读取Temperature Data (TMP_Tn)寄存器的温度数据，一个3个字节；
		{
			i = (ptr1[0]<<16) + (ptr1[1]<<8) + ptr1[2];														//将3个字节的温度数据整合成一个24位的数据
			
			Hp303bTemperature = i;
			
			if(Hp303bTemperature > 8388607)
			{
				Hp303bTemperature-=16777216;
			}
			
			Traw_sc = (double)(Hp303bTemperature / KT);														//计算温度数据
			Tempe = Hp303b_C0*0.5 + Hp303b_C1*Traw_sc;
			*Temp = ((int)(Tempe * 100));																					//这个操作的意义是什么？
			*Temp /= 100;
		}
		else
		{
			*Temp=0;
		}
		
		if(i2c_burst_read(0xee, 0x00, ptr2, 3) == 1)											//读取Pressure Data (PRS_Bn)寄存器的压力数据，一个3个字节；
		{
			i = ptr2[0];																													//将3个字节的压力数据整合成一个24位的数据
			i <<= 8;
			i |= ptr2[1];
			i <<= 8;
			i |= ptr2[2];
			
			Hp303bPressure = i;
			
			if(Hp303bPressure > 8388607)																					//判断是否负值
				Hp303bPressure = Hp303bPressure - 16777216;
			
			Praw_sc = (double)(Hp303bPressure / KP);															//计算压力数据
			Pres = Hp303b_C00 + Praw_sc*(Hp303b_C10 + Praw_sc*(Hp303b_C20 + Praw_sc*Hp303b_C30)) + Traw_sc*Hp303b_C01 + Traw_sc*Praw_sc*(Hp303b_C11 + Praw_sc*Hp303b_C21);
			*Press = ((int)(Pres * 10));																					//转换成“hpa（mbar）”单位
			*Press /= 1000;
			
			*Altitude = 4433076.923 * (1 - pow((Pres / 101325), 0.190391633));		//计算高度数据(第一个系数放大了100倍)
			*Altitude = ((int)(*Altitude));
			*Altitude /= 100;																											//消除100倍
		}
		else
		{
			*Altitude = 0;
			*Press = 0;
		}
	}
}
