/**
 * @file    mahony_filter.c
 * @brief   Mahony complementary filter implementation
 * @details SO(3) complementary filter for attitude estimation.
 *          Fuses gyro (angular velocity) and accelerometer (gravity direction)
 *          to produce stable roll/pitch/yaw estimates.
 *
 *          Algorithm overview:
 *          1. Normalize accelerometer reading (gravity reference)
 *          2. Estimate gravity direction from current quaternion
 *          3. Compute cross-product error between measured and estimated gravity
 *          4. Apply PI correction to gyro measurements
 *          5. Integrate quaternion with corrected gyro rates
 *          6. Normalize quaternion
 *          7. Extract Euler angles (ZYX convention)
 */

#include "mahony_filter.h"
#include <math.h>

/* ======================== Constants ======================== */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RAD_TO_DEG  (180.0f / (float)M_PI)
#define DEG_TO_RAD  ((float)M_PI / 180.0f)

/* Inverse square root (fast approximation for unit quaternion normalization) */
static float InvSqrt(float x)
{
    /* Quake-style fast inverse square root, or just use sqrtf */
    return 1.0f / sqrtf(x);
}

/* ======================== Public API ======================== */

void MahonyFilter_Init(MahonyFilter *mf)
{
    /* Identity quaternion: no rotation */
    mf->q0 = 1.0f;
    mf->q1 = 0.0f;
    mf->q2 = 0.0f;
    mf->q3 = 0.0f;

    mf->integralFBx = 0.0f;
    mf->integralFBy = 0.0f;
    mf->integralFBz = 0.0f;

    mf->roll  = 0.0f;
    mf->pitch = 0.0f;
    mf->yaw   = 0.0f;
}

void MahonyFilter_Update(MahonyFilter *mf,
                         float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float dt)
{
    float norm;
    float vx, vy, vz;
    float ex, ey, ez;
    float halfQ0, halfQ1, halfQ2, halfQ3;
    float qa, qb, qc;

    /* Convert gyro from deg/s to rad/s */
    gx *= DEG_TO_RAD;
    gy *= DEG_TO_RAD;
    gz *= DEG_TO_RAD;

    /* If accelerometer data is invalid (all zero), skip correction */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

        /* Normalize accelerometer measurement */
        norm = InvSqrt(ax * ax + ay * ay + az * az);
        ax *= norm;
        ay *= norm;
        az *= norm;

        /* Estimated direction of gravity from quaternion */
        /* v = 2 * (q1*q3 - q0*q2, q2*q3 + q0*q1, q0*q0 + q3*q3 - 0.5) */
        vx = 2.0f * (mf->q1 * mf->q3 - mf->q0 * mf->q2);
        vy = 2.0f * (mf->q0 * mf->q1 + mf->q2 * mf->q3);
        vz = mf->q0 * mf->q0 - mf->q1 * mf->q1 - mf->q2 * mf->q2 + mf->q3 * mf->q3;

        /* Error is cross product between estimated and measured gravity direction */
        ex = (ay * vz - az * vy);
        ey = (az * vx - ax * vz);
        ez = (ax * vy - ay * vx);

        /* Integral feedback (only if Ki > 0) */
        if (MAHONY_KI > 0.0f) {
            mf->integralFBx += MAHONY_KI * ex * dt;
            mf->integralFBy += MAHONY_KI * ey * dt;
            mf->integralFBz += MAHONY_KI * ez * dt;
            gx += mf->integralFBx;
            gy += mf->integralFBy;
            gz += mf->integralFBz;
        }

        /* Apply proportional feedback */
        gx += MAHONY_KP * ex;
        gy += MAHONY_KP * ey;
        gz += MAHONY_KP * ez;
    }

    /* Integrate quaternion (rate of change: q_dot = 0.5 * q ⊗ ω) */
    halfQ0 = 0.5f * mf->q0;
    halfQ1 = 0.5f * mf->q1;
    halfQ2 = 0.5f * mf->q2;
    halfQ3 = 0.5f * mf->q3;

    qa = mf->q0;
    qb = mf->q1;
    qc = mf->q2;

    /* q_dot = 0.5 * q ⊗ [0, gx, gy, gz] */
    mf->q0 += (-halfQ1 * gx - halfQ2 * gy - halfQ3 * gz) * dt;
    mf->q1 += ( halfQ0 * gx + qc      * gz - halfQ3 * gy) * dt; /* was: + qb*gz - qc*gy */
    mf->q2 += ( halfQ0 * gy - qb      * gz + halfQ3 * gx) * dt; /* corrected */
    mf->q3 += ( halfQ0 * gz + qb      * gy - qc      * gx) * dt;

    /* Normalise quaternion */
    norm = InvSqrt(mf->q0 * mf->q0 + mf->q1 * mf->q1 + mf->q2 * mf->q2 + mf->q3 * mf->q3);
    mf->q0 *= norm;
    mf->q1 *= norm;
    mf->q2 *= norm;
    mf->q3 *= norm;

    /* Extract Euler angles (ZYX convention, Tait-Bryan)
     * Roll (rotation about X)
     * Pitch (rotation about Y)
     * Yaw (rotation about Z)
     */
    float sinr_cosp = 2.0f * (mf->q0 * mf->q1 + mf->q2 * mf->q3);
    float cosr_cosp = 1.0f - 2.0f * (mf->q1 * mf->q1 + mf->q2 * mf->q2);
    mf->roll = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;

    float sinp = 2.0f * (mf->q0 * mf->q2 - mf->q3 * mf->q1);
    /* Clamp to avoid NaN from asinf when |sinp| > 1 due to numerical errors */
    if (sinp > 1.0f) sinp = 1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    mf->pitch = asinf(sinp) * RAD_TO_DEG;

    float siny_cosp = 2.0f * (mf->q0 * mf->q3 + mf->q1 * mf->q2);
    float cosy_cosp = 1.0f - 2.0f * (mf->q2 * mf->q2 + mf->q3 * mf->q3);
    mf->yaw = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG;
}

void MahonyFilter_GetRPY(MahonyFilter *mf, float *roll, float *pitch, float *yaw)
{
    *roll  = mf->roll;
    *pitch = mf->pitch;
    *yaw   = mf->yaw;
}
