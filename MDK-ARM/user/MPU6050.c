#include "MPU6050_Reg.h"
#include "i2c.h"
#include "stm32f1xx_hal.h"
#include "stdio.h"
#define MPU6050_ADDRESS		0xD0

#define MPU6050_MAX_DELAY 100



void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
//	I2C_GenerateSTART(I2C2, ENABLE);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
//	HAL_I2C_Mem_Write()
//	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
//	
//	I2C_SendData(I2C2, RegAddress);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTING);
//	
//	I2C_SendData(I2C2, Data);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTED);
//	
//	I2C_GenerateSTOP(I2C2, ENABLE);
	
	HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, RegAddress, I2C_MEMADD_SIZE_8BIT, &Data, 1, MPU6050_MAX_DELAY);
	
}

void MPU6050_ReadReg(uint8_t RegAddress,uint8_t *Data)
{
	//uint8_t Data;
	
//	I2C_GenerateSTART(I2C2, ENABLE);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
//	
//	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
//	
//	I2C_SendData(I2C2, RegAddress);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTED);
//	
//	I2C_GenerateSTART(I2C2, ENABLE);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
//	
//	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Receiver);
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED);
//	
//	I2C_AcknowledgeConfig(I2C2, DISABLE);
//	I2C_GenerateSTOP(I2C2, ENABLE);
//	
//	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_RECEIVED);
//	Data = I2C_ReceiveData(I2C2);
//	
//	I2C_AcknowledgeConfig(I2C2, ENABLE);
	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, RegAddress, I2C_MEMADD_SIZE_8BIT, Data, 1, MPU6050_MAX_DELAY);

}

void MPU6050_Init(void)
{
	
	MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);
	MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);
	MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x08);
	MPU6050_WriteReg(MPU6050_CONFIG, 0x06);
	MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x08);
	MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x00);
}

void MPU6050_GetID(uint8_t *Data)
{
	MPU6050_ReadReg(MPU6050_WHO_AM_I,Data);
}

void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ, 
						int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
//	uint8_t DataH, DataL;
//	MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H,&DataH);
//	MPU6050_ReadReg(MPU6050_ACCEL_XOUT_L,&DataL);
//	*AccX = (DataH << 8) | DataL;
//	
//	MPU6050_ReadReg(MPU6050_ACCEL_YOUT_H,&DataH);
//	MPU6050_ReadReg(MPU6050_ACCEL_YOUT_L,&DataL);
//	*AccY = (DataH << 8) | DataL;
//	
//	MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_H,&DataH);
//	MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_L,&DataL);
//	*AccZ = (DataH << 8) | DataL;
//	
//	MPU6050_ReadReg(MPU6050_GYRO_XOUT_H,&DataH);
//	MPU6050_ReadReg(MPU6050_GYRO_XOUT_L,&DataL);
//	*GyroX = (DataH << 8) | DataL;
//	
//	MPU6050_ReadReg(MPU6050_GYRO_YOUT_H,&DataH);
//	MPU6050_ReadReg(MPU6050_GYRO_YOUT_L,&DataL);
//	*GyroY = (DataH << 8) | DataL;
//	
//	MPU6050_ReadReg(MPU6050_GYRO_ZOUT_H,&DataH);
//	MPU6050_ReadReg(MPU6050_GYRO_ZOUT_L,&DataL);
//	*GyroZ = (DataH << 8) | DataL;

    uint8_t raw[14];  // 一次性存储 14 字节：加速度6 + 温度2 + 陀螺仪6

    // 从 ACCEL_XOUT_H (0x3B) 开始，连续读取 14 个字节
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, MPU6050_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, raw, 14, 100) != HAL_OK) {
        // 通信失败，可以选择全置 0 或保留上次数据
        return;
    }

    // 大端序拼接：高字节在前，低字节在后
    *AccX = (short int)((raw[0] << 8) | raw[1]);
    *AccY = (short int)((raw[2] << 8) | raw[3]);
    *AccZ = (short int)((raw[4] << 8) | raw[5]);

    // raw[6] 和 raw[7] 是温度，不需要就跳过

    *GyroX = (short int)((raw[8] << 8) | raw[9]);
    *GyroY = (short int)((raw[10] << 8) | raw[11]);
    *GyroZ = (short int)((raw[12] << 8) | raw[13]);
}
