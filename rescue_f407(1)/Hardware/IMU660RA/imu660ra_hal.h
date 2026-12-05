#ifndef IMU660RA_HAL_H
#define IMU660RA_HAL_H

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unshifted 7-bit addresses, selected by the SA0/SDO pin. */
#define IMU660RA_ADDR_LOW   0x68U
#define IMU660RA_ADDR_HIGH  0x69U

typedef enum {
    IMU660RA_OK = 0,
    IMU660RA_ERROR_ARGUMENT,
    IMU660RA_ERROR_I2C,
    IMU660RA_ERROR_CHIP_ID,
    IMU660RA_ERROR_CONFIG,
    IMU660RA_ERROR_DATA_READY,
    IMU660RA_ERROR_NOT_INITIALIZED
} IMU660RA_Status_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint16_t address_hal;
    HAL_StatusTypeDef hal_status;
    uint32_t hal_error;
    uint8_t chip_id;
    uint8_t internal_status;
    uint8_t initialized;
} IMU660RA_t;

typedef struct {
    int16_t acc_raw[3];    /* X, Y, Z */
    int16_t gyro_raw[3];   /* X, Y, Z */
    float acc_g[3];
    float gyro_dps[3];
} IMU660RA_Sample_t;

/*
 * Initialize the module on an I2C bus already configured and initialized
 * by the application. Pass an unshifted address. Call after HAL_Init()
 * and the system clock setup. Requires a running HAL time base.
 *
 * Both sensors are configured for 100 Hz. Full scales are +/-8 g and
 * +/-2000 deg/s. The call blocks until the first samples are ready.
 */
IMU660RA_Status_t IMU660RA_Init(IMU660RA_t *dev,
                               I2C_HandleTypeDef *hi2c,
                               uint8_t address_7bit);

/*
 * Convenience initializer for STM32F407VET6 with no existing I2C1 handle.
 * Configures I2C1 at 100 kHz, PB6=SCL and PB7=SDA, AF4 open drain.
 * Pull SCL and SDA up to 3.3 V. Keep module CS high for I2C mode.
 * When CubeMX already initializes I2C1, use IMU660RA_Init with &hi2c1.
 */
IMU660RA_Status_t IMU660RA_InitI2C1(IMU660RA_t *dev,
                                   uint8_t address_7bit);

/*
 * Read the latest X/Y/Z acceleration and angular velocity in one burst.
 * The caller's sample is updated only after a successful transfer.
 * Call from application context and serialize access to the I2C bus.
 */
IMU660RA_Status_t IMU660RA_Read(IMU660RA_t *dev, IMU660RA_Sample_t *sample);

#ifdef __cplusplus
}
#endif

#endif
