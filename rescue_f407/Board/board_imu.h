#ifndef BOARD_IMU_H
#define BOARD_IMU_H
#include <stdint.h>
/* IMU660RA 配置为 ±2 g、±250 度/秒。 */
#define BOARD_IMU_ACCEL_LSB_PER_G    16384.0f
#define BOARD_IMU_GYRO_LSB_PER_DPS     131.2f

/* 模块元件面朝上，传感器 +Y 向车头、+X 向右；返回原始轴数据。
 * 标定零偏、换车体轴、航向积分由定位模块负责。 */
typedef struct {
    int16_t accel[3], gyro[3];
    uint32_t ms;
} BoardImuSample;
void BoardImu_Init(uint32_t now_ms);
void BoardImu_Tick(uint32_t now_ms);
uint8_t BoardImu_Take(BoardImuSample *sample);
/* 仅供板级 I2C 中断分发使用。 */
void BoardImu_OnComplete(uint32_t now_ms);
void BoardImu_OnTxComplete(void);
void BoardImu_OnError(void);
#endif
