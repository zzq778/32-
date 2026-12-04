#include "imu660ra_hal.h"
#include <string.h>

#define REG_CHIP_ID          0x00U
#define REG_STATUS           0x03U
#define REG_ACC_DATA         0x0CU
#define REG_INTERNAL_STATUS  0x21U
#define REG_ACC_CONF         0x40U
#define REG_INIT_CTRL        0x59U
#define REG_INIT_ADDR_0      0x5BU
#define REG_INIT_DATA        0x5EU
#define REG_PWR_CONF         0x7CU
#define REG_PWR_CTRL         0x7DU
#define REG_CMD              0x7EU

#define BMI270_CHIP_ID       0x24U
#define CMD_SOFT_RESET       0xB6U
#define INIT_MESSAGE_MASK    0x0FU
#define INIT_OK              0x01U
#define ACC_GYR_READY        0xC0U

#define I2C_TIMEOUT_MS       50U
#define CONFIG_LOAD_WAIT_MS  20U
#define FIRST_SAMPLE_MS      150U
#define CONFIG_SIZE          8192U
#define CONFIG_CHUNK_SIZE    32U

extern const uint8_t imu660ra_config_file[CONFIG_SIZE];

static I2C_HandleTypeDef board_i2c1;

static uint8_t address_is_valid(uint8_t address)
{
    return (address == IMU660RA_ADDR_LOW) || (address == IMU660RA_ADDR_HIGH);
}

static IMU660RA_Status_t record_i2c_status(IMU660RA_t *dev,
                                         HAL_StatusTypeDef status)
{
    dev->hal_status = status;
    dev->hal_error = (status == HAL_OK) ? HAL_I2C_ERROR_NONE
                                        : HAL_I2C_GetError(dev->hi2c);
    return (status == HAL_OK) ? IMU660RA_OK : IMU660RA_ERROR_I2C;
}

static IMU660RA_Status_t read_regs(IMU660RA_t *dev, uint8_t reg,
                                  uint8_t *data, uint16_t count)
{
    return record_i2c_status(dev, HAL_I2C_Mem_Read(dev->hi2c, dev->address_hal,
                             reg, I2C_MEMADD_SIZE_8BIT, data, count,
                             I2C_TIMEOUT_MS));
}

static IMU660RA_Status_t write_regs(IMU660RA_t *dev, uint8_t reg,
                                   uint8_t *data, uint16_t count)
{
    IMU660RA_Status_t status =
        record_i2c_status(dev, HAL_I2C_Mem_Write(dev->hi2c, dev->address_hal,
                          reg, I2C_MEMADD_SIZE_8BIT, data, count,
                          I2C_TIMEOUT_MS));
    if (status == IMU660RA_OK) {
        /* Keep the bus idle after writes, including the 450 us suspend limit. */
        HAL_Delay(1U);
    }
    return status;
}

static IMU660RA_Status_t write_reg(IMU660RA_t *dev, uint8_t reg,
                                  uint8_t value)
{
    return write_regs(dev, reg, &value, 1U);
}

static IMU660RA_Status_t load_config(IMU660RA_t *dev)
{
    uint8_t chunk[CONFIG_CHUNK_SIZE];
    IMU660RA_Status_t status = write_reg(dev, REG_INIT_CTRL, 0U);

    for (uint16_t offset = 0U; offset < CONFIG_SIZE && status == IMU660RA_OK;
         offset += CONFIG_CHUNK_SIZE) {
        const uint16_t word_address = offset / 2U;
        uint8_t address[2] = {
            (uint8_t)(word_address & 0x0FU),
            (uint8_t)(word_address >> 4U)
        };

        status = write_regs(dev, REG_INIT_ADDR_0, address, sizeof address);
        if (status == IMU660RA_OK) {
            memcpy(chunk, imu660ra_config_file + offset, sizeof chunk);
            status = write_regs(dev, REG_INIT_DATA, chunk, sizeof chunk);
        }
    }

    if (status != IMU660RA_OK) {
        return status;
    }

    status = write_reg(dev, REG_INIT_CTRL, 1U);
    if (status != IMU660RA_OK) {
        return status;
    }

    HAL_Delay(CONFIG_LOAD_WAIT_MS);
    status = read_regs(dev, REG_INTERNAL_STATUS, &dev->internal_status, 1U);
    if (status != IMU660RA_OK) {
        return status;
    }

    return ((dev->internal_status & INIT_MESSAGE_MASK) == INIT_OK)
               ? IMU660RA_OK : IMU660RA_ERROR_CONFIG;
}

static IMU660RA_Status_t start_measurements(IMU660RA_t *dev)
{
    /* ACC_CONF 0xA8, ACC_RANGE 0x02, GYR_CONF 0xE8, GYR_RANGE 0x00. */
    uint8_t settings[] = {0xA8U, 0x02U, 0xE8U, 0x00U};
    IMU660RA_Status_t status =
        write_regs(dev, REG_ACC_CONF, settings, sizeof settings);
    if (status != IMU660RA_OK) {
        return status;
    }

    status = write_reg(dev, REG_PWR_CTRL, 0x06U);
    if (status != IMU660RA_OK) {
        return status;
    }

    const uint32_t start = HAL_GetTick();
    do {
        uint8_t flags;
        status = read_regs(dev, REG_STATUS, &flags, 1U);
        if (status != IMU660RA_OK) {
            return status;
        }
        if ((flags & ACC_GYR_READY) == ACC_GYR_READY) {
            return IMU660RA_OK;
        }
        HAL_Delay(1U);
    } while (HAL_GetTick() - start < FIRST_SAMPLE_MS);

    return IMU660RA_ERROR_DATA_READY;
}

IMU660RA_Status_t IMU660RA_Init(IMU660RA_t *dev,
                               I2C_HandleTypeDef *hi2c,
                               uint8_t address_7bit)
{
    if (dev == NULL) {
        return IMU660RA_ERROR_ARGUMENT;
    }

    *dev = (IMU660RA_t){0};
    if (hi2c == NULL || !address_is_valid(address_7bit)) {
        return IMU660RA_ERROR_ARGUMENT;
    }

    dev->hi2c = hi2c;
    dev->address_hal = (uint16_t)((uint16_t)address_7bit << 1U);

    HAL_Delay(2U);
    IMU660RA_Status_t status = read_regs(dev, REG_CHIP_ID, &dev->chip_id, 1U);
    if (status != IMU660RA_OK) {
        return status;
    }
    if (dev->chip_id != BMI270_CHIP_ID) {
        return IMU660RA_ERROR_CHIP_ID;
    }

    /* RESET permits the config upload even after an MCU-only reset. */
    status = write_reg(dev, REG_CMD, CMD_SOFT_RESET);
    if (status != IMU660RA_OK) {
        return status;
    }
    HAL_Delay(2U);

    status = write_reg(dev, REG_PWR_CONF, 0U);
    if (status != IMU660RA_OK) {
        return status;
    }

    status = load_config(dev);
    if (status == IMU660RA_OK) {
        status = start_measurements(dev);
    }
    dev->initialized = (status == IMU660RA_OK);
    return status;
}

IMU660RA_Status_t IMU660RA_InitI2C1(IMU660RA_t *dev, uint8_t address_7bit)
{
    if (dev == NULL || !address_is_valid(address_7bit)) {
        return IMU660RA_ERROR_ARGUMENT;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_6 | GPIO_PIN_7,
        .Mode = GPIO_MODE_AF_OD,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = GPIO_AF4_I2C1
    };
    HAL_GPIO_Init(GPIOB, &gpio);

    board_i2c1.Instance = I2C1;
    board_i2c1.Init = (I2C_InitTypeDef){
        .ClockSpeed = 100000U,
        .DutyCycle = I2C_DUTYCYCLE_2,
        .AddressingMode = I2C_ADDRESSINGMODE_7BIT,
        .DualAddressMode = I2C_DUALADDRESS_DISABLE,
        .GeneralCallMode = I2C_GENERALCALL_DISABLE,
        .NoStretchMode = I2C_NOSTRETCH_DISABLE
    };

    HAL_StatusTypeDef hal_status = HAL_I2C_Init(&board_i2c1);
    if (hal_status != HAL_OK) {
        *dev = (IMU660RA_t){.hi2c = &board_i2c1};
        return record_i2c_status(dev, hal_status);
    }

    return IMU660RA_Init(dev, &board_i2c1, address_7bit);
}

static int16_t read_axis(const uint8_t *bytes)
{
    const uint16_t value = (uint16_t)((uint16_t)bytes[0] |
                                      ((uint16_t)bytes[1] << 8U));
    return (int16_t)((value <= 32767U) ? (int32_t)value
                                      : (int32_t)value - 65536);
}

IMU660RA_Status_t IMU660RA_Read(IMU660RA_t *dev, IMU660RA_Sample_t *sample)
{
    if (dev == NULL || sample == NULL) {
        return IMU660RA_ERROR_ARGUMENT;
    }
    if (!dev->initialized) {
        return IMU660RA_ERROR_NOT_INITIALIZED;
    }

    uint8_t data[12];
    IMU660RA_Status_t status = read_regs(dev, REG_ACC_DATA, data, sizeof data);
    if (status != IMU660RA_OK) {
        return status;
    }

    for (unsigned int axis = 0U; axis < 3U; ++axis) {
        sample->acc_raw[axis] = read_axis(&data[2U * axis]);
        sample->gyro_raw[axis] = read_axis(&data[6U + 2U * axis]);
        sample->acc_g[axis] = (float)sample->acc_raw[axis] * (8.0f / 32768.0f);
        sample->gyro_dps[axis] =
            (float)sample->gyro_raw[axis] * (2000.0f / 32768.0f);
    }

    return IMU660RA_OK;
}
