/*
 * bmp280.h
 *
 *  Created on: Jul 29, 2026
 *      Author: Serdar Bozkurt
 *     Brief: BMP280 Barometric Pressure & Temperature Sensor Driver Header File
 */

#ifndef INC_BMP280_H_
#define INC_BMP280_H_

#include "main.h"
#include "config.h"

/**
  * @brief  Structure holding factory trimming/calibration parameters
  *         read from BMP280 Non-Volatile Memory (NVM)
  */
typedef struct {

	uint16_t dig_T1;
	int16_t  dig_T2;
	int16_t  dig_T3;
	uint16_t dig_P1;
	int16_t  dig_P2;
	int16_t  dig_P3;
	int16_t  dig_P4;
	int16_t  dig_P5;
	int16_t  dig_P6;
	int16_t  dig_P7;
	int16_t  dig_P8;
	int16_t  dig_P9;

} BMP280_Trimming_Parameters;

/**
  * @brief  Initializes BMP280 sensor operating mode, oversampling rates, and IIR filter
  * @param  hi2c: Pointer to I2C peripheral handle
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_Init(I2C_HandleTypeDef *hi2c);

/**
  * @brief  Reads 24 bytes of factory calibration parameters from sensor NVM
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  parameters: Pointer to calibration parameters output structure
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_ReadTrimmingParameters(I2C_HandleTypeDef *hi2c, BMP280_Trimming_Parameters *parameters);

/**
  * @brief  Reads 20-bit raw uncompensated temperature ADC value over I2C
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  raw_temperature: Pointer to 32-bit output variable holding raw ADC value
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_ReadRawTemperature(I2C_HandleTypeDef *hi2c, int32_t *raw_temperature);

/**
  * @brief  Reads 20-bit raw uncompensated pressure ADC value over I2C
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  raw_pressure: Pointer to 32-bit output variable holding raw ADC value
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_ReadRawPressure(I2C_HandleTypeDef *hi2c, int32_t *raw_pressure);

/**
  * @brief  Calculates actual compensated temperature in degrees Celsius (°C)
  * @param  raw_temperature: 20-bit raw ADC reading
  * @param  parameters: Pointer to factory trimming parameters structure
  * @retval Compensated temperature value in float (°C)
  */
float BMP280_CalculateTemperature(int32_t raw_temperature, const BMP280_Trimming_Parameters *parameters);

/**
  * @brief  Calculates actual compensated atmospheric pressure in hectopascals (hPa)
  * @param  raw_pressure: 20-bit raw ADC reading
  * @param  parameters: Pointer to factory trimming parameters structure
  * @retval Compensated pressure value in float (hPa)
  */
float BMP280_CalculatePressure(int32_t raw_pressure, const BMP280_Trimming_Parameters *parameters);

#endif /* INC_BMP280_H_ */
