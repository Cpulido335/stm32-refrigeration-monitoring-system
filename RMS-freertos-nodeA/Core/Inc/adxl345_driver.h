/*
 * adxl345_driver.h
 *
 *  Created on: Nov 23, 2026
 *      Author: Cael p.
 *
 *      Configured for my RMS project specifically ADXL345 runs at 400hz sampling rate (called output data rate in data sheet)
 *      Analog Devices recommends an I2C bus speed of 400khz (fast mode) for 400hz sampling rate instead of standard mode (100khz)
 *      DATA_READY interrupt is only interrupt that fires on INT1 after register was read and has another sample ready
 *      ADXL345 is configured to use its default address instead of its alt address and I have bridged CS to VCC on the board
 *      to tie CS high which enables I2C mode
 *
 *      https://www.analog.com/media/en/technical-documentation/data-sheets/adxl345.pdf
 */

#ifndef INC_ADXL345_DRIVER_H_
#define INC_ADXL345_DRIVER_H_

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define ADXL345_SLAVE_ADDR (0x53 << 1)
#define ADXL345_SLAVE_ALT_ADDR (0x1D << 1)
#define ADXL345_DEVICE_ID 0xE5


#define POWER_CTL_ADDR 0x2D
#define BW_RATE_ADDR 0x2C
#define DATAX0_ADDR 0x32
#define DATAY0_ADDR 0x34
#define DATAZ0_ADDR 0x36
#define INT_ENABLE_ADDR  0x2E //interrupt enable register address
#define INT_MAP_ADDR 0x2F //interrupt map register address


#define ADXL345_X_AXIS 0
#define ADXL345_Y_AXIS 1
#define ADXL345_Z_AXIS 2

#define ADXL345_READ_SUCCESS 1
#define ADXL345_READ_FAILURE 0

#define ADXL345_INIT_SUCCESS 1
#define ADXL345_INIT_FAILURE 0

#define ADXL345_CLEAR_INTERRUPT_SUCCESS 1
#define ADXL345_CLEAR_INTERRUPT_FAILURE 0

#define ADXL345_CONFIGURE_INTERRUPT_SUCCESS 1
#define ADXL345_CONFIGURE_INTERRUPT_FAILURE 0



int Init_ADXL345(I2C_HandleTypeDef *I2C_handle, UART_HandleTypeDef *huart);
int Configure_Interrupt_ADXL345(I2C_HandleTypeDef *I2C_handle);
int Read_ADXL345(I2C_HandleTypeDef *I2C_handle, short *pX, short *pY, short *pZ);
int Read_Axis_ADXL345(I2C_HandleTypeDef *I2C_handle, int axis, short *pShort);
int Clear_Interrupt_ADXL345(I2C_HandleTypeDef *I2C_handle);








#endif /* INC_ADXL345_DRIVER_H_ */
