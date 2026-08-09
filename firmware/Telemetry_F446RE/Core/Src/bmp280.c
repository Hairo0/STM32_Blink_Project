/*
 * bmp280.c
 *
 *  Created on: Jul 29, 2026
 *      Author: Serdar Bozkurt
 *     Brief: BMP280 Barometric Pressure & Temperature Sensor Driver Implementation
 */

#include "bmp280.h"
#include "config.h"

/* Global fine temperature resolution variable required for pressure compensation calculation */
static int32_t t_fine;

/**
  * @brief  Initializes BMP280 sensor oversampling rates and power mode
  * @note   Configures ctrl_meas register (0xF4) with 0xB7 (osrs_t x2, osrs_p x16, Normal Mode)
  * @param  hi2c: Pointer to I2C peripheral handle
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_Init(I2C_HandleTypeDef *hi2c) {

    uint8_t config_data = 0xB7;

    if (HAL_I2C_Mem_Write(hi2c, BMP280_ADDRESS, 0xF4, I2C_MEMADD_SIZE_8BIT, &config_data, 1, 100) != HAL_OK) {
        return ERROR_SENSOR_NOT_FOUND;
    }

    return ERROR_OK;
}

/**
  * @brief  Reads 24 bytes of factory trimming parameters from NVM (0x88) and reconstructs 16-bit words
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  parameters: Pointer to destination trimming parameters structure
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_ReadTrimmingParameters(I2C_HandleTypeDef *hi2c, BMP280_Trimming_Parameters *parameters) {

    uint8_t bmp280_temp[24];

    /* Burst read 24 bytes starting from register 0x88 */
    HAL_I2C_Mem_Read(hi2c, BMP280_ADDRESS, 0x88, I2C_MEMADD_SIZE_8BIT, bmp280_temp, 24, 100);

    /* Reconstruct 16-bit little-endian calibration constants */
    parameters->dig_T1 = (uint16_t) ((bmp280_temp[1] << 8) | bmp280_temp[0]);
    parameters->dig_T2 = (int16_t)  ((bmp280_temp[3] << 8) | bmp280_temp[2]);
    parameters->dig_T3 = (int16_t)  ((bmp280_temp[5] << 8) | bmp280_temp[4]);
    parameters->dig_P1 = (uint16_t) ((bmp280_temp[7] << 8) | bmp280_temp[6]);
    parameters->dig_P2 = (int16_t)  ((bmp280_temp[9] << 8) | bmp280_temp[8]);
    parameters->dig_P3 = (int16_t)  ((bmp280_temp[11] << 8) | bmp280_temp[10]);
    parameters->dig_P4 = (int16_t)  ((bmp280_temp[13] << 8) | bmp280_temp[12]);
    parameters->dig_P5 = (int16_t)  ((bmp280_temp[15] << 8) | bmp280_temp[14]);
    parameters->dig_P6 = (int16_t)  ((bmp280_temp[17] << 8) | bmp280_temp[16]);
    parameters->dig_P7 = (int16_t)  ((bmp280_temp[19] << 8) | bmp280_temp[18]);
    parameters->dig_P8 = (int16_t)  ((bmp280_temp[21] << 8) | bmp280_temp[20]);
    parameters->dig_P9 = (int16_t)  ((bmp280_temp[23] << 8) | bmp280_temp[22]);

    return ERROR_OK;
}

/**
  * @brief  Reads 20-bit raw uncompensated temperature ADC registers (0xFA, 0xFB, 0xFC)
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  raw_temperature: Pointer to 32-bit destination variable
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_ReadRawTemperature(I2C_HandleTypeDef *hi2c, int32_t *raw_temperature) {

    uint8_t raw_data[3];

    /* Read MSB (0xFA), LSB (0xFB), and XLSB (0xFC) registers */
    HAL_I2C_Mem_Read(hi2c, BMP280_ADDRESS, 0xFA, I2C_MEMADD_SIZE_8BIT, raw_data, 3, 100);

    /* Combine 20-bit ADC output using bitwise shift operations */
    *raw_temperature = (((uint32_t) raw_data[0] << 12) | ((uint32_t) (raw_data[1] << 4)) | ((uint32_t) (raw_data[2] >> 4)));

    return ERROR_OK;
}

/**
  * @brief  Reads 20-bit raw uncompensated pressure ADC registers (0xF7, 0xF8, 0xF9)
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  raw_pressure: Pointer to 32-bit destination variable
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t BMP280_ReadRawPressure(I2C_HandleTypeDef *hi2c, int32_t *raw_pressure) {

    uint8_t raw_data[3];

    /* Read MSB (0xF7), LSB (0xF8), and XLSB (0xF9) registers */
    HAL_I2C_Mem_Read(hi2c, BMP280_ADDRESS, 0xF7, I2C_MEMADD_SIZE_8BIT, raw_data, 3, 100);

    /* Combine 20-bit ADC output using bitwise shift operations */
    *raw_pressure = (((uint32_t) raw_data[0] << 12) | ((uint32_t) (raw_data[1] << 4)) | ((uint32_t) (raw_data[2] >> 4)));

    return ERROR_OK;
}

/**
  * @brief  Calculates actual compensated temperature in °C using Bosch compensation formulas
  * @note   Updates global `t_fine` variable required for pressure compensation calculation
  * @param  raw_temperature: 20-bit raw ADC reading
  * @param  parameters: Pointer to factory trimming parameters structure
  * @retval Compensated temperature float value in °C
  */
float BMP280_CalculateTemperature(int32_t raw_temperature, const BMP280_Trimming_Parameters *parameters) {

    int32_t var1, var2, T;

    /* Bosch datasheet compensation algorithm */
    var1 = ((((raw_temperature >> 3) - ((int32_t)parameters->dig_T1 << 1))) * ((int32_t)parameters->dig_T2)) >> 11;

    var2 = (((((raw_temperature >> 4) - ((int32_t)parameters->dig_T1)) *
              ((raw_temperature >> 4) - ((int32_t)parameters->dig_T1))) >> 12) *
            ((int32_t)parameters->dig_T3)) >> 14;

    t_fine = var1 + var2;

    T = (t_fine * 5 + 128) >> 8;

    /* Output in DegC float format */
    return (float)T / 100.0f;
}

/**
  * @brief  Calculates actual compensated atmospheric pressure in hPa using 64-bit integer arithmetic
  * @param  raw_pressure: 20-bit raw ADC reading
  * @param  parameters: Pointer to factory trimming parameters structure
  * @retval Compensated atmospheric pressure float value in hPa
  */
float BMP280_CalculatePressure(int32_t raw_pressure, const BMP280_Trimming_Parameters *parameters) {

    int64_t var1, var2, p;

    /* Bosch datasheet compensation algorithm using 64-bit precision to prevent overflow */
    var1 = ((int64_t) t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)parameters->dig_P6;
    var2 = var2 + ((var1 * (int64_t)parameters->dig_P5) << 17);
    var2 = var2 + (((int64_t)parameters->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)parameters->dig_P3) >> 8) + ((var1 * (int64_t)parameters->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)parameters->dig_P1) >> 33;

    if (var1 == 0) {
        return 0.0f; /* Prevent division by zero exception */
    }

    p = 1048576 - raw_pressure;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)parameters->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)parameters->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)parameters->dig_P7) << 4);

    /* Output converted from Pa in Q24.8 format to hPa float format */
    return (float)p / 256.0f / 100.0f;
}
