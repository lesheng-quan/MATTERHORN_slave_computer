/**
 * @file    mahony_filter.h
 * @brief   Mahony complementary filter for attitude estimation
 * @details Fuses gyroscope and accelerometer data to estimate
 *          roll, pitch, yaw angles in degrees.
 *          Based on Robert Mahony's SO(3) complementary filter.
 *
 *          Reference:
 *          Mahony, R., Hamel, T., & Pflimlin, J.-M. (2008).
 *          "Nonlinear Complementary Filters on the Special Orthogonal Group."
 *          IEEE Transactions on Automatic Control, 53(5), 1203-1218.
 */

#ifndef __MAHONY_FILTER_H
#define __MAHONY_FILTER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== Configuration ======================== */

/**
 * @brief Mahony filter parameters
 *        Kp: proportional gain (accelerometer correction strength)
 *        Ki: integral gain (bias estimation)
 *        Typical values: Kp = 2.0~5.0, Ki = 0.0~0.1
 */
#define MAHONY_KP   2.0f
#define MAHONY_KI   0.01f

/* ======================== Data Types ======================== */

typedef struct {
    float q0;       /**< Quaternion component w */
    float q1;       /**< Quaternion component x */
    float q2;       /**< Quaternion component y */
    float q3;       /**< Quaternion component z */

    float integralFBx;  /**< Integral feedback x (gyro bias estimate) */
    float integralFBy;  /**< Integral feedback y */
    float integralFBz;  /**< Integral feedback z */

    float roll;     /**< Estimated roll angle (degrees) */
    float pitch;    /**< Estimated pitch angle (degrees) */
    float yaw;      /**< Estimated yaw angle (degrees) */
} MahonyFilter;

/* ======================== Public API ======================== */

/**
 * @brief Initialize Mahony filter to identity quaternion
 * @param mf Pointer to MahonyFilter structure
 */
void MahonyFilter_Init(MahonyFilter *mf);

/**
 * @brief Update Mahony filter with new IMU data
 * @param mf      Pointer to MahonyFilter structure
 * @param gx      Gyroscope X in deg/s
 * @param gy      Gyroscope Y in deg/s
 * @param gz      Gyroscope Z in deg/s
 * @param ax      Accelerometer X in m/s^2
 * @param ay      Accelerometer Y in m/s^2
 * @param az      Accelerometer Z in m/s^2
 * @param dt      Time step in seconds (e.g. 0.002 for 500Hz)
 */
void MahonyFilter_Update(MahonyFilter *mf,
                         float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float dt);

/**
 * @brief Get Euler angles from the filter (already stored in mf->roll/pitch/yaw)
 * @param mf   Pointer to MahonyFilter structure
 * @param roll  Output roll in degrees
 * @param pitch Output pitch in degrees
 * @param yaw   Output yaw in degrees
 */
void MahonyFilter_GetRPY(MahonyFilter *mf, float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif /* __MAHONY_FILTER_H */
