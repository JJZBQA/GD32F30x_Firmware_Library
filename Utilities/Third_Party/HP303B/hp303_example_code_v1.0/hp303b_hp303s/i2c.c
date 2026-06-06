#include "i2c.h"

/**************************** 
*名称：i2c_delay
*功能：I2C延时 (请根据MCU速度 调节大小)
*参数：无
*返回：无
*****************************/
void i2c_delay(void)
{
  volatile uint8_t cnt = 5;

  while(cnt--);
}

/**************************** 
*名称：i2c_io_init
*功能：初始化I2C IO 推挽输出高
*参数：无
*返回：无
*****************************/
void i2c_io_init(void)
{
	GPIO_InitTypeDef  GPIO_InitStructure = { 0 };
	
	I2C_SDA_GPIO_CLK_ENABLE();
	I2C_SCL_GPIO_CLK_ENABLE();
	
	GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStructure.Pull = GPIO_NOPULL;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	
	GPIO_InitStructure.Pin  = I2C_SDA_PIN;
	HAL_GPIO_Init(I2C_SDA_PORT, &GPIO_InitStructure);
	
	GPIO_InitStructure.Pin  = I2C_SCL_PIN;
	HAL_GPIO_Init(I2C_SCL_PORT, &GPIO_InitStructure);
	
	I2C_SDA_HIGH();                                  //置位状态
  I2C_SCL_HIGH();
}

/**************************** 
*名称：i2c_sda_output
*功能：配置I2C SDA 推挽输出
*参数：无
*返回：无
*****************************/
void i2c_sda_output(void)
{
	GPIO_InitTypeDef  GPIO_InitStructure = { 0 };
	
	I2C_SDA_GPIO_CLK_ENABLE();
	
	GPIO_InitStructure.Pin  = I2C_SDA_PIN;
	GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStructure.Pull = GPIO_NOPULL;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	HAL_GPIO_Init(I2C_SDA_PORT, &GPIO_InitStructure);
}

/**************************** 
*名称：i2c_sda_input
*功能：配置I2C SDA 输入
*参数：无
*返回：无
*****************************/
void i2c_sda_input(void)
{
	GPIO_InitTypeDef  GPIO_InitStructure = { 0 };
	
	I2C_SDA_GPIO_CLK_ENABLE();
	
	GPIO_InitStructure.Pin  = I2C_SDA_PIN;
	GPIO_InitStructure.Mode = GPIO_MODE_INPUT;
	GPIO_InitStructure.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(I2C_SDA_PORT, &GPIO_InitStructure);
}

/**************************** 
*名称：i2c_start
*功能：I2C 发起一个启动信号 
*参数：无
*返回：无
*****************************/
void i2c_start(void)
{
	I2C_SCL_HIGH();               
  i2c_delay();
	
  I2C_SDA_HIGH();               
  i2c_delay();
	
  I2C_SDA_LOW();								
  i2c_delay();
	
  I2C_SCL_LOW();                
  i2c_delay();
}

/**************************** 
*名称：i2c_stop
*功能：I2C 发起一个停止信号 
*参数：无
*返回：无
*****************************/
void i2c_stop(void)
{
	I2C_SDA_LOW();								
  i2c_delay();
	
	I2C_SCL_HIGH();               
  i2c_delay();
	
  I2C_SDA_HIGH();               
  i2c_delay();
}

/**************************** 
*名称：i2c_put_ack
*功能：I2C 输出一个ACK信号 
*参数：Ack---I2C_ACK   应答
*			 		---I2C_NOACK 无应答
*返回：无
*****************************/
void i2c_put_ack(uint8_t Ack)
{
	I2C_SCL_LOW();                
  i2c_delay();
	
	if(Ack == I2C_ACK)
    I2C_SDA_LOW();   //应答
  else
    I2C_SDA_HIGH();  //无应答
	
  i2c_delay();
	
	I2C_SCL_HIGH();               
  i2c_delay();
	
	I2C_SCL_LOW();                
  i2c_delay();
}

/**************************** 
*名称：i2c_get_ack
*功能：I2C 获取ACK信号 
*参数：无
*返回：I2C_ACK   ---  应答
*			 I2C_NOACK ---  无应答
*****************************/
uint8_t i2c_get_ack(void)
{
	uint8_t ack;
	
	I2C_SCL_LOW();                
  i2c_delay();
	
	i2c_sda_input();   	//SDA配置为输入模式(开漏模式可以不用切换方向)
	
	I2C_SCL_HIGH();               
  i2c_delay();
	
	if(I2C_SDA_READ())
  ack = I2C_NOACK;     //无应答
  else
  ack = I2C_ACK;       //应答
	
	I2C_SCL_LOW();                
  i2c_delay();
	
	i2c_sda_output();		//SDA配置为输出模式
	
	return ack;             	//返回应答位
}

/**************************** 
*名称：i2c_write_byte
*功能：I2C 写一字节 
*参数：Data---需要写入的1字节数据
*返回：I2C_ACK   ---  应答
*			 I2C_NOACK ---  无应答
*****************************/
uint8_t i2c_write_byte(uint8_t Data)
{
	uint8_t cnt;
	
	for(cnt=0;cnt<8;cnt++)
	{
		I2C_SCL_LOW();                
		i2c_delay();
		
		if(Data & 0x80)
      I2C_SDA_HIGH();                              
    else
      I2C_SDA_LOW();    
		
    Data <<= 1;
    i2c_delay();
		
		I2C_SCL_HIGH();               
		i2c_delay();
	}
	
	I2C_SCL_LOW();                
	i2c_delay();
	
	return i2c_get_ack();
}

/**************************** 
*名称：i2c_read_byte
*功能：I2C 读一字节 
*参数：无
*返回：读取到的一字节数据
*****************************/
uint8_t i2c_read_byte(void)
{
	uint8_t cnt;
  uint8_t Data;
	
	I2C_SCL_LOW();                
	i2c_delay();
	
	i2c_sda_input();
	
	for(cnt=0;cnt<8;cnt++)
	{
		I2C_SCL_HIGH();               
		i2c_delay();
		
		Data <<= 1;
		
		if(I2C_SDA_READ())
      Data |= 0x01;
		else
			Data &= 0xFE;
		
		i2c_delay();
		
		I2C_SCL_LOW();                
		i2c_delay();
	}
	
	i2c_sda_output();
	return Data;
}

/**************************** 
*名称：i2c_write
*功能：I2C 写N字节 
*参数：chip_addr---器件地址
*		   ptr---数据缓冲区
*      length---数据长度
*返回：true---成功
*      false---失败
*****************************/
uint8_t i2c_write(uint8_t chip_addr, uint8_t *ptr, uint8_t length)
{
	uint8_t i;
	
	i2c_start();	//发起起始信号
	
	if(i2c_write_byte(chip_addr)==I2C_ACK)
	{
		for(i=0;i<length;i++)
		{
			i2c_write_byte(ptr[i]);
		}
		i2c_stop();
		return true;
	}
	
	//此处说明操作失败，则发起一次停止信号再退出
	i2c_stop();
	return false;
}

/**************************** 
*名称：i2c_read
*功能：I2C 读N字节 
*参数：chip_addr---器件地址
*		   ptr---数据缓冲区
*      length---数据长度
*返回：true---成功
*      false---失败
*****************************/
uint8_t i2c_read(uint8_t chip_addr, uint8_t *ptr, uint8_t length)
{
	uint8_t i;
	
	if(length==0)
	return false;
	
	length -= 1;
	
	i2c_start();	//发起起始信号
	
	if(i2c_write_byte(chip_addr|0x01)==I2C_ACK)
	{
		for(i=0;i<length;i++)
		{
			ptr[i] = i2c_read_byte();
			i2c_put_ack(I2C_ACK);
		}
		
		ptr[i] = i2c_read_byte();
		i2c_put_ack(I2C_NOACK);
		
		i2c_stop();
		return true;
	}
	
	//此处说明操作失败，则发起一次停止信号再退出
	i2c_stop();
	return false;
}

/**************************** 
*名称：i2c_write_single
*功能：I2C 写往器件中写单字节 
*参数：chip_addr---器件地址
*		   Data---数据
*返回：true---成功
*      false---失败
*****************************/
uint8_t i2c_write_single(uint8_t chip_addr, uint8_t Data)
{
	if(i2c_write(chip_addr,&Data,1))
		return true;
	else
		return false;
}

/**************************** 
*名称：i2c_burst_write
*功能：I2C 突发写
*参数：chip_addr---器件地址
*			 reg_addr---寄存器地址
*			 ptr---数据缓冲区
*      length---数据长度
*返回：true---成功
*      false---失败
*****************************/
uint8_t i2c_burst_write(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length)
{
	uint8_t i;
	
	i2c_start();	//发起起始信号
	
	if(i2c_write_byte(chip_addr)==I2C_ACK)
	{
		if(i2c_write_byte(reg_addr)==I2C_ACK)
		{
			for(i=0;i<length;i++)
			{
				i2c_write_byte(ptr[i]);
			}
			i2c_stop();
			return true;
		}
	}
	
	//此处说明操作失败，则发起一次停止信号再退出
	i2c_stop();
	return false;
}

/**************************** 
*名称：i2c_burst_read
*功能：I2C 突发读
*参数：chip_addr---器件地址
*			 reg_addr---寄存器地址
*			 ptr---数据缓冲区
*      length---数据长度
*返回：true---成功
*      false---失败
*****************************/
uint8_t i2c_burst_read(uint8_t chip_addr, uint8_t reg_addr, uint8_t *ptr, uint8_t length)
{
	if(i2c_write(chip_addr,&reg_addr,1))
	{
		if(i2c_read(chip_addr,ptr,length))
				return true;
	}
	
	return false;
}








