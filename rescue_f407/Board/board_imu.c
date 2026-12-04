#include "board_imu.h"
#include "i2c.h"

extern const uint8_t imu660ra_config_file[8192];

/* IMU660RA (BMI270): CSB 拉高、SDO 接地，I2C1 PB6/PB7，100 Hz、±250 dps、±2 g。 */
#define IMU_ADDR (0x69U << 1)
#define IO_TIMEOUT_MS 20U
#define CONFIG_TIMEOUT_MS 1500U /* 8 KiB 在 100 kHz 下约需 740 ms。 */
enum { INIT, WRITE, SAMPLE, ADDRESS, READ };
enum { CHECK_ID = 1, LOAD_ADDR = 4, LOAD_DATA = 5, CHECK_INIT = 7 };
static const struct { uint8_t reg, value; uint16_t wait_ms; } init[] = {
    {0x7E, 0xB6, 3},   /* soft reset */
    {0x00, 0x24, 1},   /* CHIP_ID: read and verify */
    {0x7C, 0x00, 1},   /* disable advanced power save; wait >=450 us */
    {0x59, 0x00, 1},   /* prepare configuration load */
    {0x5B, 0x00, 1},   /* INIT_ADDR_0/1 = 0 */
    {0x5E, 0x00, 1},   /* upload the complete configuration in one burst */
    {0x59, 0x01, 150}, /* complete load, then wait before checking status */
    {0x21, 0x01, 1},   /* INTERNAL_STATUS.message = init_ok */
    {0x40, 0xA8, 2},   /* accelerometer: 100 Hz, normal filter */
    {0x41, 0x00, 2},   /* accelerometer: +/-2 g */
    {0x42, 0xE8, 2},   /* gyroscope: 100 Hz, performance mode */
    {0x43, 0x03, 2},   /* gyroscope: +/-250 dps */
    {0x7D, 0x0E, 80}   /* enable accel/gyro/temperature; wait for startup */
};
static uint8_t rx[12], tx[2], read_reg;
static volatile uint8_t done, error, tx_done;
static volatile uint32_t completed_ms;
static uint8_t state, step, fresh, read_init;
static uint16_t delay_ms;
static uint32_t started_ms;
static BoardImuSample latest;

static int16_t read16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[1] << 8) | p[0]);
}

/* 释放被中断传输占住的总线：9 个 SCL 时钟及 STOP。 */
static void i2c1_bus_clear(void)
{
    GPIO_InitTypeDef gpio = {0};
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    HAL_I2C_DeInit(&hi2c1);
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);
    for (unsigned i = 0; i < 9U; ++i) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);
    MX_I2C1_Init();
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 3, 0);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}

void BoardImu_Init(uint32_t now_ms)
{
    (void)now_ms;
    i2c1_bus_clear();
    state = INIT;
    step = fresh = done = error = tx_done = read_init = 0;
    delay_ms = 100;
    started_ms = HAL_GetTick();
}

void BoardImu_OnComplete(uint32_t now_ms)
{
    completed_ms = now_ms;
    done = 1;
}
void BoardImu_OnTxComplete(void)
{
    completed_ms = HAL_GetTick();
    tx_done = 1;
}
void BoardImu_OnError(void) { error = 1; }

static void next_init(uint32_t now_ms)
{
    delay_ms = init[step++].wait_ms;
    started_ms = now_ms;
    state = INIT;
}

static void start_read(uint8_t reg, uint32_t now_ms)
{
    read_reg = reg;
    done = error = tx_done = 0; /* 先清标志，避免抹掉刚到达的完成中断。 */
    state = ADDRESS;
    started_ms = now_ms;
    if (HAL_I2C_Master_Transmit_IT(&hi2c1, IMU_ADDR, &read_reg, 1) != HAL_OK)
        BoardImu_Init(now_ms);
}

void BoardImu_Tick(uint32_t now_ms)
{
    uint32_t elapsed = now_ms - started_ms;
    uint32_t timeout = (state == WRITE && step == LOAD_DATA)
                       ? CONFIG_TIMEOUT_MS : IO_TIMEOUT_MS;
    if (error || ((state == WRITE || state == ADDRESS || state == READ) &&
                  elapsed >= timeout)) {
        BoardImu_Init(now_ms); /* 中断缺失/总线故障：恢复外设并从软复位重试。 */
        return;
    }
    if (state == INIT) {
        if (elapsed < delay_ms) return;
        if (step == sizeof init / sizeof init[0]) {
            state = SAMPLE;
            started_ms = now_ms;
            return;
        }
        read_init = 1;
        if (step == CHECK_ID || step == CHECK_INIT) {
            start_read(init[step].reg, now_ms);
            return;
        }
        tx[0] = init[step].value;
        tx[1] = 0;
        uint8_t *data = step == LOAD_DATA ? (uint8_t *)imu660ra_config_file : tx;
        uint16_t size = step == LOAD_DATA ? sizeof imu660ra_config_file :
                        (step == LOAD_ADDR ? 2U : 1U);
        done = error = 0;
        state = WRITE;
        started_ms = now_ms;
        if (HAL_I2C_Mem_Write_IT(&hi2c1, IMU_ADDR, init[step].reg,
                               I2C_MEMADD_SIZE_8BIT, data, size) != HAL_OK)
            BoardImu_Init(now_ms);
        return;
    }
    if (state == WRITE) {
        if (done) { done = 0; next_init(now_ms); }
        return;
    }
    if (state == SAMPLE) {
        if (elapsed < 10U) return;
        read_init = 0;
        start_read(0x0C, now_ms);
        return;
    }
    if (state == ADDRESS) {
        /* 保留分开发送地址/接收的方式，给 STOP 至少 1 ms 完成时间。 */
        if (!tx_done || now_ms - completed_ms < 1U) return;
        done = error = tx_done = 0;
        state = READ;
        started_ms = now_ms;
        if (HAL_I2C_Master_Receive_IT(&hi2c1, IMU_ADDR, rx,
                                     read_init ? 1U : sizeof rx) != HAL_OK)
            BoardImu_Init(now_ms);
        return;
    }
    if (!done) return;
    done = 0;
    if (read_init) {
        uint8_t value = step == CHECK_INIT ? rx[0] & 0x0FU : rx[0];
        if (value != init[step].value) BoardImu_Init(now_ms);
        else next_init(now_ms);
        return;
    }
    for (unsigned i = 0; i < 3; ++i) {
        latest.accel[i] = read16(rx + i * 2U);
        latest.gyro[i] = read16(rx + 6U + i * 2U);
    }
    latest.ms = completed_ms;
    fresh = 1;
    state = SAMPLE;
    started_ms = now_ms;
}

uint8_t BoardImu_Take(BoardImuSample *sample)
{
    if (!sample || !fresh) return 0;
    *sample = latest;
    fresh = 0;
    return 1;
}
