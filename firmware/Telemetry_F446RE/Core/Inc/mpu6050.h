/*
 * mpu6050.h
 *
 *  Created on: Jul 31, 2026
 *      Author: Serdar Bozkurt
 *     Brief: MPU6050 6-DOF IMU Driver Header File (I2C Bus Interface)
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "main.h"
#include "config.h"

/**
  * @brief  Structure holding converted physical IMU measurements
  */
typedef struct {
    float ACCEL_X;  /* Accelerometer X-axis output (g or m/s²) */
    float ACCEL_Y;  /* Accelerometer Y-axis output (g or m/s²) */
    float ACCEL_Z;  /* Accelerometer Z-axis output (g or m/s²) */
    float GYRO_X;   /* Gyroscope X-axis output (°/s) */
    float GYRO_Y;   /* Gyroscope Y-axis output (°/s) */
    float GYRO_Z;   /* Gyroscope Z-axis output (°/s) */
} MPU6050_ACCEL_GYRO;

/**
  * @brief  Initializes MPU6050 registers (Wakes device from sleep mode & enables internal clock)
  * @param  hi2c: Pointer to I2C peripheral handle
  * @retval Custom error status (ERROR_OK on success, ERROR_TIMEOUT or ERROR_SENSOR_NOT_FOUND on failure)
  */
error_t MPU6050_Init(I2C_HandleTypeDef *hi2c);

/**
  * @brief  Reads raw 16-bit IMU registers over I2C and converts them to physical units
  * @param  hi2c: Pointer to I2C peripheral handle
  * @param  real_accel_gyro: Pointer to output data structure
  * @retval Custom error status (ERROR_OK on success, ERROR_TIMEOUT on communication failure)
  */
error_t MPU6050_ReadRealAccelGyro(I2C_HandleTypeDef *hi2c, MPU6050_ACCEL_GYRO *real_accel_gyro);

#endif /* INC_MPU6050_H_ */
