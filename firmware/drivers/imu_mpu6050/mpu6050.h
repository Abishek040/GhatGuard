#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool    initialized;
    uint8_t who_am_i;
    float   ax_g, ay_g, az_g;
    float   gx_dps, gy_dps, gz_dps;
    float   accel_mag_g;
    float   temp_c;
    float   bias_gx, bias_gy, bias_gz;
    float   bias_ax, bias_ay;
    bool    hard_brake;
    bool    high_yaw_rate;
    uint32_t read_ok;
    uint32_t read_err;
} mpu6050_t;

bool mpu6050_init(mpu6050_t *dev);
bool mpu6050_read(mpu6050_t *dev, float hard_brake_g, float high_yaw_dps);
bool mpu6050_calibrate(mpu6050_t *dev, uint16_t samples);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H */
