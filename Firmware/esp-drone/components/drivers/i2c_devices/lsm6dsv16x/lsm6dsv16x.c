/**
 * Minimal native ESP-IDF driver for the ST LSM6DSV16X IMU.
 *
 * The sensor is configured for 960 Hz, +/-16 g, and +/-2000 dps.
 * Raw output is returned in the sensor's register units:
 *   accelerometer: 0.488 mg/LSB
 *   gyroscope:     70 mdps/LSB
 */
#include "lsm6dsv16x.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LSM6DSV16X_REG_INT1_CTRL       0x0D
#define LSM6DSV16X_REG_WHO_AM_I       0x0F
#define LSM6DSV16X_REG_CTRL1_XL       0x10
#define LSM6DSV16X_REG_CTRL2_G        0x11
#define LSM6DSV16X_REG_CTRL3_C        0x12
#define LSM6DSV16X_REG_CTRL6         0x15
#define LSM6DSV16X_REG_CTRL8_XL       0x17
#define LSM6DSV16X_REG_OUTX_L_G       0x22

#define LSM6DSV16X_CTRL3_SW_RESET     (1U << 0)
#define LSM6DSV16X_CTRL3_BDU          (1U << 6)
#define LSM6DSV16X_CTRL3_IF_INC       (1U << 2)
#define LSM6DSV16X_INT1_DRDY_XL       (1U << 0)
#define LSM6DSV16X_INT1_DRDY_G        (1U << 1)

// ODR 960 Hz is 1001b in bits [3:0] of CTRL1_XL and CTRL2_G.
#define LSM6DSV16X_ODR_960_HZ         0x09
// CTRL6 FS_G = 0100b selects +/-2000 dps.
#define LSM6DSV16X_GYRO_FS_2000_DPS   0x04
// CTRL8 FS_XL = 11b selects +/-16 g.
#define LSM6DSV16X_ACCEL_FS_16_G      0x03

static I2C_Dev *lsm6dsv16xI2c;
static uint8_t lsm6dsv16xAddress;

static bool writeRegister(uint8_t reg, uint8_t value)
{
    return i2cdevWriteByte(lsm6dsv16xI2c, lsm6dsv16xAddress, reg, value);
}

static bool readRegister(uint8_t reg, uint8_t *value)
{
    return i2cdevReadReg8(lsm6dsv16xI2c, lsm6dsv16xAddress, reg, 1, value);
}

void lsm6dsv16xInit(I2C_Dev *i2cPort)
{
    lsm6dsv16xI2c = i2cPort;
    lsm6dsv16xAddress = LSM6DSV16X_ADDRESS_LOW;
}

bool lsm6dsv16xTestConnection(void)
{
    uint8_t whoAmI = 0;

    for (uint8_t address = LSM6DSV16X_ADDRESS_LOW;
         address <= LSM6DSV16X_ADDRESS_HIGH; address++) {
        lsm6dsv16xAddress = address;
        if (readRegister(LSM6DSV16X_REG_WHO_AM_I, &whoAmI) &&
            whoAmI == LSM6DSV16X_WHO_AM_I_VALUE) {
            return true;
        }
    }

    return false;
}

uint8_t lsm6dsv16xGetAddress(void)
{
    return lsm6dsv16xAddress;
}

bool lsm6dsv16xConfigure(void)
{
    // Reset the device, then wait for the reset to complete.
    if (!writeRegister(LSM6DSV16X_REG_CTRL3_C, LSM6DSV16X_CTRL3_SW_RESET)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // Block data update and register auto-increment.
    if (!writeRegister(LSM6DSV16X_REG_CTRL3_C,
                       LSM6DSV16X_CTRL3_BDU | LSM6DSV16X_CTRL3_IF_INC)) {
        return false;
    }

    // Accelerometer and gyro at 960 Hz, matching the original integration.
    if (!writeRegister(LSM6DSV16X_REG_CTRL1_XL, LSM6DSV16X_ODR_960_HZ) ||
        !writeRegister(LSM6DSV16X_REG_CTRL2_G, LSM6DSV16X_ODR_960_HZ) ||
        !writeRegister(LSM6DSV16X_REG_CTRL6, LSM6DSV16X_GYRO_FS_2000_DPS) ||
        !writeRegister(LSM6DSV16X_REG_CTRL8_XL, LSM6DSV16X_ACCEL_FS_16_G)) {
        return false;
    }

    return lsm6dsv16xSetDataReadyInterrupt();
}

bool lsm6dsv16xSetDataReadyInterrupt(void)
{
    // Route both accelerometer and gyro data-ready events to INT1.
    return writeRegister(LSM6DSV16X_REG_INT1_CTRL,
                         LSM6DSV16X_INT1_DRDY_XL | LSM6DSV16X_INT1_DRDY_G);
}

bool lsm6dsv16xGetMotion6(int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buffer[12];

    // Registers are contiguous: gyro XYZ at 0x22, followed by accel XYZ at 0x28.
    if (!i2cdevReadReg8(lsm6dsv16xI2c, lsm6dsv16xAddress,
                        LSM6DSV16X_REG_OUTX_L_G, sizeof(buffer), buffer)) {
        return false;
    }

    *gx = (int16_t)(((uint16_t)buffer[1] << 8) | buffer[0]);
    *gy = (int16_t)(((uint16_t)buffer[3] << 8) | buffer[2]);
    *gz = (int16_t)(((uint16_t)buffer[5] << 8) | buffer[4]);
    *ax = (int16_t)(((uint16_t)buffer[7] << 8) | buffer[6]);
    *ay = (int16_t)(((uint16_t)buffer[9] << 8) | buffer[8]);
    *az = (int16_t)(((uint16_t)buffer[11] << 8) | buffer[10]);

    return true;
}
