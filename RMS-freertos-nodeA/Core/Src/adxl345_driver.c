/*
 * adxl345_driver.c
 *
 *  Created on: Nov 25, 2026
 *      Author: Cael P.
 */
#include "adxl345_driver.h"



//returns 1 if init successful
int Init_ADXL345(I2C_HandleTypeDef *I2C_handle, UART_HandleTypeDef *huart)
{

	if(HAL_I2C_IsDeviceReady(I2C_handle, ADXL345_SLAVE_ADDR, 5, 200) != HAL_OK) //five trials in one second
	{
		HAL_UART_Transmit(huart, (uint8_t *)"ADXL345 INIT FAILED\r\n", sizeof("ADXL345 INIT FAILED\r\n") - 1, 100);

		return ADXL345_INIT_FAILURE; //ADXL345 is not ready
	}


	//check device ID
	uint8_t deviceID = 0;

	if (HAL_I2C_Mem_Read(I2C_handle, ADXL345_SLAVE_ADDR, 0x00, 1, &deviceID, 1, 20) != HAL_OK || deviceID != ADXL345_DEVICE_ID)
	{
		HAL_UART_Transmit(huart, (uint8_t *)"ADXL345 INIT FAILED\r\n", sizeof("ADXL345 INIT FAILED\r\n") - 1, 100);
	    return ADXL345_INIT_FAILURE;
	}

	uint8_t power_settings = 0b00001000; //measurement bit high to enable measurement mode, a 0 would leave it in standby mode
	uint8_t power_data[2] = {POWER_CTL_ADDR, power_settings};

	if(HAL_I2C_Master_Transmit(I2C_handle, ADXL345_SLAVE_ADDR, power_data, 2, 200) != HAL_OK)
	{
		HAL_UART_Transmit(huart, (uint8_t *)"ADXL345 INIT FAILED\r\n", sizeof("ADXL345 INIT FAILED\r\n") - 1, 100);
		return ADXL345_INIT_FAILURE;
	}

	//set sampling rate to 400hz
	uint8_t bw_rate_settings = 0b00001100; //1100 = rate code for 400hz as explained in datasheet
	uint8_t bw_rate_data[2] = {BW_RATE_ADDR, bw_rate_settings};

	if(HAL_I2C_Master_Transmit(I2C_handle, ADXL345_SLAVE_ADDR, bw_rate_data, 2, 200) != HAL_OK)
	{
		HAL_UART_Transmit(huart, (uint8_t *)"ADXL345 INIT FAILED\r\n", sizeof("ADXL345 INIT FAILED\r\n") - 1, 100);
		return ADXL345_INIT_FAILURE;
	}

	return ADXL345_INIT_SUCCESS;
}



int Configure_Interrupt_ADXL345(I2C_HandleTypeDef *I2C_handle)
{
	uint8_t int_map_settings =0b00000000; //"Any bits set to 0 in this register send their respective interrupts to the INT1 pin"
	uint8_t int_map_data[2] = {INT_MAP_ADDR, int_map_settings};
	if(HAL_I2C_Master_Transmit(I2C_handle, ADXL345_SLAVE_ADDR, int_map_data, 2, 200) != HAL_OK)
	{
		return ADXL345_CONFIGURE_INTERRUPT_FAILURE;
	}

	//well set the map before we actually turn the interrupt on because it will start firing interrupts instantly
	uint8_t int_enable_settings =0b10000000; //D7 set to 1 means the DATA_READY interrupt will be enabled
	uint8_t int_enable_data[2] = {INT_ENABLE_ADDR, int_enable_settings};
	if(HAL_I2C_Master_Transmit(I2C_handle, ADXL345_SLAVE_ADDR, int_enable_data, 2, 200) != HAL_OK)
	{
		return ADXL345_CONFIGURE_INTERRUPT_FAILURE;
	}

	//with these settings we are now generating interrupt for DATA_READY events on INT1 pin of the ADXL345, INT1 is active high, we,re not inverting it

	//read from the data registers one time to set DATA_READY to 0 to give time for interrupt hanlder to detect rising edges in main loops
	short x = 0, y = 0, z = 0;
	if (Read_ADXL345(I2C_handle, &x, &y, &z) != 1)
	{
		return ADXL345_CONFIGURE_INTERRUPT_FAILURE;
	}

	return ADXL345_CONFIGURE_INTERRUPT_SUCCESS;
}

//read from 0x32 to 0x37
int Read_ADXL345(I2C_HandleTypeDef *I2C_handle, short *pX, short *pY, short *pZ)
{
	uint8_t buffer[6] = {0};


	 if (HAL_I2C_Mem_Read(I2C_handle,  ADXL345_SLAVE_ADDR, DATAX0_ADDR, 1, buffer, 6, 20) != HAL_OK)
	 {
		 return ADXL345_READ_FAILURE;
	 }


	*pX = ((uint16_t)buffer[1] << 8) | buffer[0];
	*pY = ((uint16_t)buffer[3] << 8) | buffer[2];
	*pZ = ((uint16_t)buffer[5] << 8) | buffer[4];

	return ADXL345_READ_SUCCESS;
}



int Read_Axis_ADXL345(I2C_HandleTypeDef *I2C_handle, int axis, short *pShort)
{
	if (axis < 0 || axis > 2 || pShort == NULL) return 0;


	uint8_t buffer[6] = {0};


	if (HAL_I2C_Mem_Read(I2C_handle,  ADXL345_SLAVE_ADDR, DATAX0_ADDR, 1, buffer, 6, 20) != HAL_OK)
	{
	 return ADXL345_READ_FAILURE;
	}


	switch(axis)
	{
		case 0: //0 = X axis selected
			*pShort = ((uint16_t)buffer[1] << 8) | buffer[0];
			break;
		case 1: //1 = Y axis selected
			*pShort = ((uint16_t)buffer[3] << 8) | buffer[2];
			break;
		case 2: //2 = Z axis selected
			*pShort = ((uint16_t)buffer[5] << 8) | buffer[4];
			break;
		default:
			return ADXL345_READ_FAILURE;
	}

	return ADXL345_READ_SUCCESS;
}



int Clear_Interrupt_ADXL345(I2C_HandleTypeDef *I2C_handle)
{
	//read and discard old accelerometer data
	short x, y, z;

	if (Read_ADXL345(I2C_handle, &x, &y, &z) != ADXL345_READ_SUCCESS)
	{
		return ADXL345_CLEAR_INTERRUPT_FAILURE;
	}

	return ADXL345_CLEAR_INTERRUPT_SUCCESS;
}



















