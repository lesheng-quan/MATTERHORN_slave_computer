/**
 * @file    bmi088.c
 * @brief   BMI088 IMU driver implementation for DJI C board (STM32F407)
 * @details SPI1 interface with separate CS pins for accel (PA4) and gyro (PC4)
 *
 *          SPI1 pin assignment (DJI C board):
 *            SCK  = PA5 (SPI1_SCK)
 *            MISO = PA6 (SPI1_MISO)
 *            MOSI = PA7 (SPI1_MOSI)
 *            Accel CS = PA4 (GPIO output)
 *            Gyro CS  = PC4 (GPIO output)
 *
 *          BMI088 SPI protocol:
 *            Read:  first byte = reg | 0x80, then dummy 0x00, then data
 *            Write: first byte = reg & 0x7F, then data
 *            Accel read needs 1 dummy byte after the command
 *            Max SPI clock: 10 MHz for accel, 10 MHz for gyro
 */

#include "bmi088.h"
#include <string.h>

/* ======================== SPI Handle ======================== */
static SPI_HandleTypeDef hspi1;

/* ======================== CS Pin Definitions ======================== */
#define ACCEL_CS_GPIO_PORT   GPIOA
#define ACCEL_CS_GPIO_PIN    GPIO_PIN_4

#define GYRO_CS_GPIO_PORT    GPIOC
#define GYRO_CS_GPIO_PIN     GPIO_PIN_4

/* ======================== CS Macros ======================== */
#define ACCEL_CS_LOW()   HAL_GPIO_WritePin(ACCEL_CS_GPIO_PORT, ACCEL_CS_GPIO_PIN, GPIO_PIN_RESET)
#define ACCEL_CS_HIGH()  HAL_GPIO_WritePin(ACCEL_CS_GPIO_PORT, ACCEL_CS_GPIO_PIN, GPIO_PIN_SET)
#define GYRO_CS_LOW()    HAL_GPIO_WritePin(GYRO_CS_GPIO_PORT, GYRO_CS_GPIO_PIN, GPIO_PIN_RESET)
#define GYRO_CS_HIGH()   HAL_GPIO_WritePin(GYRO_CS_GPIO_PORT, GYRO_CS_GPIO_PIN, GPIO_PIN_SET)

/* ======================== Sensitivity (set during init) ======================== */
static float accel_sensitivity = BMI088_ACCEL_SENS_3G;  /* LSB/g */
static float gyro_sensitivity  = BMI088_GYRO_SENS_1000;  /* LSB/(deg/s) */

/* ======================== Internal SPI Functions ======================== */

/**
 * @brief Write a single byte to accel register
 */
static void BMI088_AccelWriteReg(uint8_t reg, uint8_t data)
{
    uint8_t txBuf[2];
    txBuf[0] = reg & BMI088_SPI_WRITE_BIT;
    txBuf[1] = data;

    ACCEL_CS_LOW();
    HAL_SPI_Transmit(&hspi1, txBuf, 2, 10);
    ACCEL_CS_HIGH();
}

/**
 * @brief Read bytes from accel register
 * @note  BMI088 accel requires a dummy byte after the command byte
 */
static void BMI088_AccelReadReg(uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint8_t cmdByte = reg | BMI088_SPI_READ_BIT;

    ACCEL_CS_LOW();
    HAL_SPI_Transmit(&hspi1, &cmdByte, 1, 10);
    /* Dummy byte for accel (required per BMI088 datasheet) */
    uint8_t dummy = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, &dummy, buf, 1, 10);
    if (len > 0) {
        HAL_SPI_Receive(&hspi1, buf, len, 10);
    }
    ACCEL_CS_HIGH();
}

/**
 * @brief Write a single byte to gyro register
 */
static void BMI088_GyroWriteReg(uint8_t reg, uint8_t data)
{
    uint8_t txBuf[2];
    txBuf[0] = reg & BMI088_SPI_WRITE_BIT;
    txBuf[1] = data;

    GYRO_CS_LOW();
    HAL_SPI_Transmit(&hspi1, txBuf, 2, 10);
    GYRO_CS_HIGH();
}

/**
 * @brief Read bytes from gyro register
 */
static void BMI088_GyroReadReg(uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint8_t cmdByte = reg | BMI088_SPI_READ_BIT;

    GYRO_CS_LOW();
    HAL_SPI_Transmit(&hspi1, &cmdByte, 1, 10);
    HAL_SPI_Receive(&hspi1, buf, len, 10);
    GYRO_CS_HIGH();
}

/* ======================== SPI1 & GPIO Init ======================== */

/**
 * @brief Initialize SPI1 peripheral and CS GPIO pins
 */
static void BMI088_SPI_GPIO_Init(void)
{
    /* Enable clocks */
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Configure SPI1 pins: PA5=SCK, PA6=MISO, PA7=MOSI */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin       = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Configure Accel CS pin: PA4 */
    GPIO_InitStruct.Pin       = GPIO_PIN_4;
    GPIO_InitStruct.Mode      = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = 0;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    ACCEL_CS_HIGH();  /* Deselect */

    /* Configure Gyro CS pin: PC4 */
    GPIO_InitStruct.Pin       = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    GYRO_CS_HIGH();  /* Deselect */

    /* Configure SPI1: Master, 8-bit, CPOL=Low, CPHA=High (Mode 1 for BMI088)
     * Prescaler: APB2=84MHz, /8 = 10.5MHz (BMI088 max 10MHz, acceptable) */
    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase          = SPI_PHASE_2EDGE;
    hspi1.Init.NSS               = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;  /* 84/8 = 10.5 MHz */
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial     = 7;

    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        /* SPI init error */
    }
}

/* ======================== Delay Helper ======================== */
/* BMI088 softreset needs ~1ms, accel config change ~1ms, gyro ~30ms */
static void BMI088_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

/* ======================== Public API Implementation ======================== */

BMI088_Status BMI088_Init(void)
{
    uint8_t chipId = 0;

    /* Step 1: Initialize SPI1 and GPIO */
    BMI088_SPI_GPIO_Init();

    /* Step 2: Softreset accelerometer */
    BMI088_AccelWriteReg(BMI088_ACCEL_SOFTRESET_REG, 0xB6);
    BMI088_DelayMs(2);

    /* Step 3: Softreset gyroscope */
    BMI088_GyroWriteReg(BMI088_GYRO_SOFTRESET_REG, 0xB6);
    BMI088_DelayMs(50);

    /* Step 4: Verify accelerometer chip ID */
    BMI088_AccelReadReg(BMI088_ACCEL_CHIP_ID_REG, &chipId, 1);
    if (chipId != BMI088_ACCEL_CHIP_ID_VALUE) {
        return BMI088_ERR_ACCEL_ID;
    }

    /* Step 5: Verify gyroscope chip ID */
    BMI088_GyroReadReg(BMI088_GYRO_CHIP_ID_REG, &chipId, 1);
    if (chipId != BMI088_GYRO_CHIP_ID_VALUE) {
        return BMI088_ERR_GYRO_ID;
    }

    /* Step 6: Configure accelerometer
     * Set accel range to ±3g first, then ODR */
    BMI088_AccelWriteReg(BMI088_ACCEL_RANGE_REG, BMI088_ACCEL_RANGE_3G);
    BMI088_DelayMs(1);
    accel_sensitivity = BMI088_ACCEL_SENS_3G;

    /* Set accel ODR to 200Hz, normal mode */
    BMI088_AccelWriteReg(BMI088_ACCEL_CONF_REG, BMI088_ACCEL_ODR_200);
    BMI088_DelayMs(1);

    /* Enable accel: PWR_CTRL = 0x04 (accel_enable=1) */
    BMI088_AccelWriteReg(BMI088_ACCEL_PWR_CTRL_REG, 0x04);
    BMI088_DelayMs(5);

    /* PWR_CONF: 0x00 = active mode */
    BMI088_AccelWriteReg(BMI088_ACCEL_PWR_CONF_REG, 0x00);
    BMI088_DelayMs(1);

    /* Step 7: Configure gyroscope
     * Set gyro range to ±1000 deg/s */
    BMI088_GyroWriteReg(BMI088_GYRO_RANGE_REG, BMI088_GYRO_RANGE_1000);
    BMI088_DelayMs(1);
    gyro_sensitivity = BMI088_GYRO_SENS_1000;

    /* Set gyro bandwidth: 116Hz ODR 1000Hz */
    BMI088_GyroWriteReg(BMI088_GYRO_BANDWIDTH_REG, BMI088_GYRO_BW_116_ODR_1000);
    BMI088_DelayMs(1);

    return BMI088_OK;
}

void BMI088_ReadAccel(float *ax, float *ay, float *az)
{
    uint8_t buf[6];

    /* Read 6 bytes starting from ACCEL_X_LSB (0x12) */
    BMI088_AccelReadReg(BMI088_ACCEL_X_LSB_REG, buf, 6);

    /* Combine LSB and MSB (16-bit signed, little-endian) */
    int16_t rawX = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t rawY = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t rawZ = (int16_t)((buf[5] << 8) | buf[4]);

    /* Convert to m/s^2: raw / sensitivity * 9.80665 */
    *ax = (float)rawX / accel_sensitivity * 9.80665f;
    *ay = (float)rawY / accel_sensitivity * 9.80665f;
    *az = (float)rawZ / accel_sensitivity * 9.80665f;
}

void BMI088_ReadGyro(float *gx, float *gy, float *gz)
{
    uint8_t buf[6];

    /* Read 6 bytes starting from GYRO_X_LSB (0x02) */
    BMI088_GyroReadReg(BMI088_GYRO_X_LSB_REG, buf, 6);

    /* Combine LSB and MSB (16-bit signed, little-endian) */
    int16_t rawX = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t rawY = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t rawZ = (int16_t)((buf[5] << 8) | buf[4]);

    /* Convert to deg/s: raw / sensitivity */
    *gx = (float)rawX / gyro_sensitivity;
    *gy = (float)rawY / gyro_sensitivity;
    *gz = (float)rawZ / gyro_sensitivity;
}

void BMI088_ReadAll(BMI088_Data *data)
{
    BMI088_ReadAccel(&data->accel[0], &data->accel[1], &data->accel[2]);
    BMI088_ReadGyro(&data->gyro[0], &data->gyro[1], &data->gyro[2]);
}

uint8_t BMI088_GetAccelChipID(void)
{
    uint8_t id = 0;
    BMI088_AccelReadReg(BMI088_ACCEL_CHIP_ID_REG, &id, 1);
    return id;
}

uint8_t BMI088_GetGyroChipID(void)
{
    uint8_t id = 0;
    BMI088_GyroReadReg(BMI088_GYRO_CHIP_ID_REG, &id, 1);
    return id;
}
