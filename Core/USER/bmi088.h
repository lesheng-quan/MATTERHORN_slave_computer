/**
 * @file    bmi088.h
 * @brief   BMI088 IMU driver for DJI C board (STM32F407)
 * @details SPI1 interface, accelerometer + gyroscope reading
 *          Accel CS: PA4, Gyro CS: PC4
 *          SPI1: SCK=PA5, MISO=PA6, MOSI=PA7
 */

#ifndef __BMI088_H
#define __BMI088_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== BMI088 Chip IDs ======================== */
#define BMI088_ACCEL_CHIP_ID_VALUE    0x1E
#define BMI088_GYRO_CHIP_ID_VALUE     0x0F

/* ======================== Accel Registers ======================== */
#define BMI088_ACCEL_CHIP_ID_REG      0x00
#define BMI088_ACCEL_ERR_REG          0x02
#define BMI088_ACCEL_STATUS_REG       0x03
#define BMI088_ACCEL_X_LSB_REG        0x12
#define BMI088_ACCEL_X_MSB_REG        0x13
#define BMI088_ACCEL_Y_LSB_REG        0x14
#define BMI088_ACCEL_Y_MSB_REG        0x15
#define BMI088_ACCEL_Z_LSB_REG        0x16
#define BMI088_ACCEL_Z_MSB_REG        0x17
#define BMI088_ACCEL_CONF_REG         0x40
#define BMI088_ACCEL_RANGE_REG        0x41
#define BMI088_ACCEL_PWR_CONF_REG     0x7C
#define BMI088_ACCEL_PWR_CTRL_REG     0x7D
#define BMI088_ACCEL_SOFTRESET_REG    0x7E

/* ======================== Gyro Registers ======================== */
#define BMI088_GYRO_CHIP_ID_REG       0x00
#define BMI088_GYRO_X_LSB_REG         0x02
#define BMI088_GYRO_X_MSB_REG         0x03
#define BMI088_GYRO_Y_LSB_REG         0x04
#define BMI088_GYRO_Y_MSB_REG         0x05
#define BMI088_GYRO_Z_LSB_REG         0x06
#define BMI088_GYRO_Z_MSB_REG         0x07
#define BMI088_GYRO_RANGE_REG         0x0F
#define BMI088_GYRO_BANDWIDTH_REG     0x10
#define BMI088_GYRO_SOFTRESET_REG     0x14

/* ======================== Accel Range Settings ======================== */
#define BMI088_ACCEL_RANGE_3G         0x00
#define BMI088_ACCEL_RANGE_6G         0x01
#define BMI088_ACCEL_RANGE_12G        0x02
#define BMI088_ACCEL_RANGE_24G        0x03

/* Accel sensitivity: LSB/g for each range */
#define BMI088_ACCEL_SENS_3G          10920.0f   /* 32768 / 3 */
#define BMI088_ACCEL_SENS_6G          5460.0f    /* 32768 / 6 */
#define BMI088_ACCEL_SENS_12G         2730.0f    /* 32768 / 12 */
#define BMI088_ACCEL_SENS_24G         1365.0f    /* 32768 / 24 */

/* ======================== Gyro Range Settings ======================== */
#define BMI088_GYRO_RANGE_2000        0x00
#define BMI088_GYRO_RANGE_1000        0x01
#define BMI088_GYRO_RANGE_500         0x02
#define BMI088_GYRO_RANGE_250         0x03
#define BMI088_GYRO_RANGE_125         0x04

/* Gyro sensitivity: LSB/(°/s) for each range */
#define BMI088_GYRO_SENS_2000         16.4f
#define BMI088_GYRO_SENS_1000         32.8f
#define BMI088_GYRO_SENS_500          65.6f
#define BMI088_GYRO_SENS_250          131.2f
#define BMI088_GYRO_SENS_125          262.4f

/* ======================== Gyro Bandwidth Settings ======================== */
#define BMI088_GYRO_BW_532_ODR_2000   0x00
#define BMI088_GYRO_BW_230_ODR_2000   0x01
#define BMI088_GYRO_BW_116_ODR_1000   0x02
#define BMI088_GYRO_BW_47_ODR_400     0x03
#define BMI088_GYRO_BW_23_ODR_200     0x04
#define BMI088_GYRO_BW_12_ODR_100     0x05
#define BMI088_GYRO_BW_64_ODR_3200    0x06
#define BMI088_GYRO_BW_32_ODR_1600    0x07

/* ======================== Accel ODR/Conf Settings ======================== */
#define BMI088_ACCEL_ODR_12_5         0x05
#define BMI088_ACCEL_ODR_25           0x06
#define BMI088_ACCEL_ODR_50           0x07
#define BMI088_ACCEL_ODR_100          0x08
#define BMI088_ACCEL_ODR_200          0x09
#define BMI088_ACCEL_ODR_400          0x0A
#define BMI088_ACCEL_ODR_800          0x0B
#define BMI088_ACCEL_ODR_1600         0x0C

/* ======================== SPI Read/Write Flags ======================== */
#define BMI088_SPI_READ_BIT           0x80
#define BMI088_SPI_WRITE_BIT          0x7F  /* AND mask for write */

/* ======================== Return Status ======================== */
typedef enum {
    BMI088_OK = 0,
    BMI088_ERR_ACCEL_ID = 1,
    BMI088_ERR_GYRO_ID  = 2,
    BMI088_ERR_SPI      = 3,
    BMI088_ERR_SOFTRESET = 4
} BMI088_Status;

/* ======================== IMU Data Structure ======================== */
typedef struct {
    float accel[3];     /* m/s^2 */
    float gyro[3];      /* deg/s */
} BMI088_Data;

/* ======================== Public API ======================== */

/**
 * @brief Initialize BMI088: SPI1 + GPIO config, softreset, set range/ODR
 * @return BMI088_OK on success, error code otherwise
 */
BMI088_Status BMI088_Init(void);

/**
 * @brief Read accelerometer data
 * @param ax acceleration X in m/s^2
 * @param ay acceleration Y in m/s^2
 * @param az acceleration Z in m/s^2
 */
void BMI088_ReadAccel(float *ax, float *ay, float *az);

/**
 * @brief Read gyroscope data
 * @param gx angular velocity X in deg/s
 * @param gy angular velocity Y in deg/s
 * @param gz angular velocity Z in deg/s
 */
void BMI088_ReadGyro(float *gx, float *gy, float *gz);

/**
 * @brief Read all IMU data at once
 * @param data pointer to BMI088_Data structure
 */
void BMI088_ReadAll(BMI088_Data *data);

/**
 * @brief Get accel chip ID (for diagnostics)
 * @return chip ID value
 */
uint8_t BMI088_GetAccelChipID(void);

/**
 * @brief Get gyro chip ID (for diagnostics)
 * @return chip ID value
 */
uint8_t BMI088_GetGyroChipID(void);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H */
