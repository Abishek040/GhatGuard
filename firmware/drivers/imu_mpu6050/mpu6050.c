#include "mpu6050.h"
#include "gg_config.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include <math.h>
#include <string.h>

/* MPU-6050 Register Map (InvenSense RM-MPU-6000A Rev 4.2) */
#define REG_SMPLRT_DIV    0x19U
#define REG_CONFIG        0x1AU
#define REG_GYRO_CONFIG   0x1BU
#define REG_ACCEL_CONFIG  0x1CU
#define REG_ACCEL_XOUT_H  0x3BU
#define REG_PWR_MGMT_1    0x6BU
#define REG_WHO_AM_I      0x75U

/* Full-scale sensitivity: +/- 4 g => 8192 LSB/g, +/- 500 dps => 65.5 LSB/dps */
#define ACCEL_LSB_PER_G   8192.0f
#define GYRO_LSB_PER_DPS  65.5f

static bool write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    int ret = i2c_write_timeout_us(GG_I2C_PORT, GG_MPU6050_I2C_ADDR, buf, 2, false, 5000);
    return (ret == 2);
}

static bool read_regs(uint8_t start_reg, uint8_t *dst, size_t len) {
    int w = i2c_write_timeout_us(GG_I2C_PORT, GG_MPU6050_I2C_ADDR, &start_reg, 1, true, 5000);
    if (w != 1) return false;
    int r = i2c_read_timeout_us(GG_I2C_PORT, GG_MPU6050_I2C_ADDR, dst, len, false, 8000);
    return (r == (int)len);
}

static int16_t be16(const uint8_t *p) {
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

bool mpu6050_init(mpu6050_t *dev) {
    if (!dev) return false;
    memset(dev, 0, sizeof(*dev));

    uint8_t who = 0;
    if (!read_regs(REG_WHO_AM_I, &who, 1)) {
        return false;
    }
    dev->who_am_i = who;
    /* Accept standard 0x68 as well as common silicon clones (0x70, 0x71, 0x72, 0x98) */
    if (who != 0x68U && who != 0x70U && who != 0x71U && who != 0x72U && who != 0x98U) {
        return false;
    }

    if (!write_reg(REG_PWR_MGMT_1, 0x00U)) return false;   /* Wake up, internal 8 MHz */
    sleep_ms(10);
    if (!write_reg(REG_SMPLRT_DIV, 0x09U)) return false;   /* 100 Hz sample rate */
    if (!write_reg(REG_CONFIG, 0x03U))     return false;   /* DLPF ~44 Hz */
    if (!write_reg(REG_GYRO_CONFIG, 0x08U))  return false; /* +/- 500 deg/s */
    if (!write_reg(REG_ACCEL_CONFIG, 0x08U)) return false; /* +/- 4 g */

    dev->initialized = true;
    return true;
}

bool mpu6050_read(mpu6050_t *dev, float hard_brake_g, float high_yaw_dps) {
    if (!dev || !dev->initialized) return false;

    uint8_t raw[14];
    if (!read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
        dev->read_err++;
        return false;
    }

    int16_t ax = be16(&raw[0]);
    int16_t ay = be16(&raw[2]);
    int16_t az = be16(&raw[4]);
    int16_t tp = be16(&raw[6]);
    int16_t gx = be16(&raw[8]);
    int16_t gy = be16(&raw[10]);
    int16_t gz = be16(&raw[12]);

    dev->ax_g   = (float)ax / ACCEL_LSB_PER_G - dev->bias_ax;
    dev->ay_g   = (float)ay / ACCEL_LSB_PER_G - dev->bias_ay;
    dev->az_g   = (float)az / ACCEL_LSB_PER_G;
    dev->temp_c = (float)tp / 340.0f + 36.53f;

    dev->gx_dps = (float)gx / GYRO_LSB_PER_DPS - dev->bias_gx;
    dev->gy_dps = (float)gy / GYRO_LSB_PER_DPS - dev->bias_gy;
    dev->gz_dps = (float)gz / GYRO_LSB_PER_DPS - dev->bias_gz;

    dev->accel_mag_g = sqrtf(dev->ax_g * dev->ax_g + dev->ay_g * dev->ay_g + dev->az_g * dev->az_g);

    float horiz_g = sqrtf(dev->ax_g * dev->ax_g + dev->ay_g * dev->ay_g);
    dev->hard_brake    = (horiz_g >= hard_brake_g);
    dev->high_yaw_rate = (fabsf(dev->gz_dps) >= high_yaw_dps);
    dev->read_ok++;
    return true;
}

bool mpu6050_calibrate(mpu6050_t *dev, uint16_t samples) {
    if (!dev || !dev->initialized || samples == 0U) return false;
    float sum_ax = 0, sum_ay = 0, sum_gx = 0, sum_gy = 0, sum_gz = 0;
    uint16_t ok = 0;
    dev->bias_ax = dev->bias_ay = 0.0f;
    dev->bias_gx = dev->bias_gy = dev->bias_gz = 0.0f;

    for (uint16_t i = 0; i < samples; ++i) {
        if (mpu6050_read(dev, 99.0f, 999.0f)) {
            sum_ax += dev->ax_g;
            sum_ay += dev->ay_g;
            sum_gx += dev->gx_dps;
            sum_gy += dev->gy_dps;
            sum_gz += dev->gz_dps;
            ok++;
        }
        sleep_ms(5);
    }
    if (ok < (samples / 2U)) return false;
    dev->bias_ax = sum_ax / (float)ok;
    dev->bias_ay = sum_ay / (float)ok;
    dev->bias_gx = sum_gx / (float)ok;
    dev->bias_gy = sum_gy / (float)ok;
    dev->bias_gz = sum_gz / (float)ok;
    return true;
}
