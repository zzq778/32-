#include "i2c.h"
#include "board_imu.h"

void BoardOled_OnComplete(void);
void BoardOled_OnError(void);

/* I2C1=IMU，I2C2=OLED；只分发完成标志，解析留在各自 Tick。 */
void I2C1_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&hi2c1); }
void I2C1_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&hi2c1); }
void I2C2_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&hi2c2); }
void I2C2_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&hi2c2); }

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *bus)
{
    if (bus->Instance == I2C1) BoardImu_OnComplete(HAL_GetTick());
    else if (bus->Instance == I2C2) BoardOled_OnComplete();
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *bus)
{
    if (bus->Instance == I2C1) BoardImu_OnComplete(HAL_GetTick());
}
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *bus)
{
    if (bus->Instance == I2C1) BoardImu_OnTxComplete();
}
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *bus)
{
    if (bus->Instance == I2C1) BoardImu_OnComplete(HAL_GetTick());
}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *bus)
{
    if (bus->Instance == I2C1) BoardImu_OnError();
    else if (bus->Instance == I2C2) BoardOled_OnError();
}
