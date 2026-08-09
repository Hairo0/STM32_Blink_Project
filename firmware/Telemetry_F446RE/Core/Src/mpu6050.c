/*
 * mpu6050.c
 *
 *  Created on: Jul 31, 2026
 *      Author: Serdar Bozkurt
 *     Brief: MPU6050 6-DOF IMU Sensor Driver Implementation
 */

#include "config.h"
#include "mpu6050.h"

/**
  * @brief  Initializes MPU6050 IMU peripheral over I2C
  * @param  hi2c: Pointer to I2C peripheral handle
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t MPU6050_Init(I2C_HandleTypeDef *hi2c){

    uint8_t config_data = 0x00;     /* Clear SLEEP bit in PWR_MGMT_1 to wake up sensor */
    uint8_t interrupt_data = 0x01;  /* Enable DATA_RDY_EN (Data Ready Interrupt) bit */

    /* Wake up device and select internal 8MHz oscillator */
    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDRESS, MPU6050_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &config_data, 1, 100) != HAL_OK){
        return ERROR_SENSOR_NOT_FOUND;
    }

    /* Configure interrupt line for raw data availability notification */
    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDRESS, MPU6050_INTERRUPT_ENABLE, I2C_MEMADD_SIZE_8BIT, &interrupt_data, 1, 100) != HAL_OK){
        return ERROR_SENSOR_NOT_FOUND;
    }

    return ERROR_OK;
}

/**
  * @brief  Reads 14 consecutive raw bytes (Accel X/Y/Z, Temp, Gyro X/Y/Z) and scales to physical units
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  real_accel_gyro: Pointer to destination structure for converted physical float measurements
  * @retval Custom error status (ERROR_OK on success, ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t MPU6050_ReadRealAccelGyro(I2C_HandleTypeDef *hi2c, MPU6050_ACCEL_GYRO *real_accel_gyro){

    uint8_t raw_data[14];

    /* Burst read 14 registers starting from ACCEL_XOUT_H (0x3B) over I2C bus */
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDRESS, 0x3B, I2C_MEMADD_SIZE_8BIT, raw_data, 14, 100) != HAL_OK) {
        return ERROR_SENSOR_NOT_FOUND;
    }

    /* Bitwise shift & mask hybrid approach: Combine High and Low bytes into signed 16-bit integers */
    /* Scale raw values to physical units: Accel +/-2g range (16384 LSB/g), Gyro +/-250 deg/s range (131 LSB/deg/s) */
    real_accel_gyro->ACCEL_X = (int16_t) ((raw_data[0] << 8) | raw_data[1]) / 16384.0f;
    real_accel_gyro->ACCEL_Y = (int16_t) ((raw_data[2] << 8) | raw_data[3]) / 16384.0f;
    real_accel_gyro->ACCEL_Z = (int16_t) ((raw_data[4] << 8) | raw_data[5]) / 16384.0f;

    /* Skipping raw_data[6] & raw_data[7] (Internal Temperature Sensor Registers) */

    real_accel_gyro->GYRO_X  = (int16_t) ((raw_data[8] << 8) | raw_data[9]) / 131.0f;
    real_accel_gyro->GYRO_Y  = (int16_t) ((raw_data[10] << 8) | raw_data[11]) / 131.0f;
    real_accel_gyro->GYRO_Z  = (int16_t) ((raw_data[12] << 8) | raw_data[13]) / 131.0f;

    return ERROR_OK;
}
