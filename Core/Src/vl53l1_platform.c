/**
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

#include "vl53l1_platform.h"
#include <string.h>
#include <time.h>
#include <math.h>
#include "main.h"

#define I2C_TIMEOUT 100

extern I2C_HandleTypeDef hi2c1;

int8_t VL53L1_WriteMulti( uint16_t dev, uint16_t index, uint8_t *pdata, uint32_t count) {
	uint8_t status = 255; // assume failure to begin

	HAL_StatusTypeDef hal_status = HAL_I2C_Mem_Write(&hi2c1, dev, index,
			I2C_MEMADD_SIZE_16BIT, pdata, count, I2C_TIMEOUT);
	
	if (hal_status == HAL_OK) status = 0;
	
	return status;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t index, uint8_t *pdata, uint32_t count){
	uint8_t status = 255;
	HAL_StatusTypeDef hal_status;
	
	hal_status = HAL_I2C_Mem_Read(&hi2c1, dev, index, I2C_MEMADD_SIZE_16BIT, pdata, count, I2C_TIMEOUT);

	if (hal_status == HAL_OK) status = 0;
	
	return status;
}

int8_t VL53L1_WrByte(uint16_t dev, uint16_t index, uint8_t data) {
	uint8_t status = 255;
	
	status = VL53L1_WriteMulti(dev, index, &data, 1);
	return status;
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t index, uint16_t data) {
	uint8_t status = 255;
	// sensor is big endian, need to switch bytes before sending/reading
	uint8_t b[2] = { data >> 8, data & 0xFF };
	
	status = VL53L1_WriteMulti(dev, index, b, 2);
	
	return status;
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t index, uint32_t data) {
	uint8_t status = 255;
	// same as above
	uint8_t b[4] = { data >> 24, data >> 16, data >> 8, data };
	status = VL53L1_WriteMulti(dev, index, b, 4);
	
	return status;
}

int8_t VL53L1_RdByte(uint16_t dev, uint16_t index, uint8_t *data) {
	uint8_t status = 255;
	
	status = VL53L1_ReadMulti(dev, index, data, 1);
	
	return status;
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t index, uint16_t *data) {

	uint8_t b[2];
	
	int8_t status = VL53L1_ReadMulti(dev, index, b, 2);
	// flip data for big endian read
	// write if success
	if (status == 0) {
		*data = ((uint16_t)b[0] << 8) | b[1];
	}
	
	return status;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t index, uint32_t *data) {
	
	uint8_t b[4];

	int8_t status = VL53L1_ReadMulti(dev, index, b, 4);
	//flip data for big endian
	//write if success
	if (status == 0) {
		*data = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
	}
	
	return status;
}

int8_t VL53L1_WaitMs(uint16_t dev, int32_t wait_ms){
	
	HAL_Delay(wait_ms);
	return 0;
}
