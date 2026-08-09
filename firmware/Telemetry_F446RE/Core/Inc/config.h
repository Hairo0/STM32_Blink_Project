/*
 * config.h
 *
 *  Created on: Jul 28, 2026
 *      Author: Serdar Bozkurt
 *     Brief: Global System Configuration, Telemetry Frame Definition, and CRC Utilities
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>

/* Telemetry Frame Synchronization Headers */
#define HEADER_1 0xAA
#define HEADER_2 0x55

/* I2C Slave Device Addresses (7-bit address left-shifted by 1 for STM32 HAL compatibility) */
#define BMP280_ADDRESS  (0x76 << 1)
#define MPU6050_ADDRESS (0x69 << 1)

/* BMP280 Register Definitions */
#define BMP280_ID_ADDRESS 0xD0
#define BMP280_ID_RESET   0x58

/* MPU6050 Register Definitions */
#define MPU6050_PWR_MGMT_1       0x6B
#define MPU6050_INTERRUPT_ENABLE 0x38

/**
  * @brief System-wide error status codes for fault isolation
  */
typedef enum {
    ERROR_OK = 0,
    ERROR_TIMEOUT = 1,
    ERROR_SENSOR_NOT_FOUND = 2,
} error_t;

/* Enforce 1-byte struct member alignment to prevent compiler padding in network binary frames */
#pragma pack(push, 1)

/**
  * @brief Telemetry Frame Structure (Total Size: 40 Bytes)
  */
typedef struct {
    uint8_t header1;            /* Sync byte 1 (0xAA) */
    uint8_t header2;            /* Sync byte 2 (0x55) */

    uint16_t sequence_number;   /* Rolling packet counter for loss detection */
    uint8_t payload_length;     /* Length of binary payload (32 Bytes) */
    uint8_t packet_type;        /* Packet identifier (0x01: Telemetry Data) */

    /* 32-Byte Payload (IEEE-754 Single-Precision Floats) */
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float temperature;
    float pressure;

    uint16_t crc;               /* 16-bit CRC checksum calculated over preceding fields */
} TelemetryPacket_t;

#pragma pack(pop)

/**
  * @brief  Calculates CRC-16/CCITT Checksum over a binary buffer
  * @param  buffer: Pointer to input data array
  * @param  length: Number of bytes to evaluate
  * @retval Computed 16-bit CRC checksum
  */
static inline uint16_t crc_function(uint8_t *buffer, uint16_t length) {
    uint16_t crc = 0x0000;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= (uint16_t)buffer[i] << 8;
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

#endif /* INC_CONFIG_H_ */
