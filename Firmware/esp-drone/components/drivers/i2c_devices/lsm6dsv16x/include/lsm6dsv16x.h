/**
 * Minimal native ESP-IDF driver for the ST LSM6DSV16X IMU.
 */
#ifndef LSM6DSV16X_H
#define LSM6DSV16X_H

#include <stdint.h>
#include <stdbool.h>

#include "i2cdev.h"

#define LSM6DSV16X_ADDRESS_LOW       0x6A
#define LSM6DSV16X_ADDRESS_HIGH      0x6B
#define LSM6DSV16X_WHO_AM_I_VALUE    0x70

void lsm6dsv16xInit(I2C_Dev *i2cPort);
bool lsm6dsv16xTestConnection(void);
uint8_t lsm6dsv16xGetAddress(void);
bool lsm6dsv16xConfigure(void);
bool lsm6dsv16xSetDataReadyInterrupt(void);
bool lsm6dsv16xGetMotion6(int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz);

#endif
