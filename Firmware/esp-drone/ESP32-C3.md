# ESP-FLY on ESP32-C3

Use the build for your exact board. Both profiles auto-detect the MPU6050
or LSM6DSV16X on the same I2C pins and use the same motor order for either IMU.
Only the S3 firmware can swap the I2C pins and reverse the motor order.

| Signal | XIAO ESP32-C3 | ESP32-C3 SuperMini |
| --- | --- | --- |
| Motors M1, M2, M3, M4 | GPIO2, GPIO4, GPIO5, GPIO8 | GPIO2, GPIO3, GPIO4, GPIO5 |
| Battery divider midpoint (2:1) | GPIO3 | GPIO0 |
| IMU SDA / SCL | GPIO6 / GPIO7 | GPIO6 / GPIO7 |
| IMU INT / INT1 | GPIO9 | GPIO8 |
| Low-battery LED (active high) | GPIO21 | GPIO21 |
| Status LED (active low) | GPIO10 | GPIO9 |

GPIO2, GPIO8 and GPIO9 are boot strapping pins. GPIO9 must be high at reset
for normal boot and GPIO8 must be high when GPIO9 is pulled low for flashing.
Check these levels on the assembled board with props removed. If the loads
prevent flashing, isolate them during flashing. Before powering the motors,
verify that the selected boot levels keep their gates off through reset.
GPIO21 can also carry ROM UART0 TX output before the firmware takes over.

Use 3.3 V I2C pull-ups and a common ground. Both C3 profiles use 24 kHz motor
PWM and pulse M1 through M4 after IMU calibration. The optical-flow/range
deck and buzzer remain disabled by default on C3.

## Build

From the checkout root in an ESP-IDF v5.0.7 terminal, configure each build
folder once, then build it. This keeps the root S3 config separate.

```powershell
$env:IDF_TARGET = 'esp32c3'
cmake -S . -B build_xiao_c3 -G Ninja -DIDF_TARGET=esp32c3 "-DSDKCONFIG=$PWD/build_xiao_c3/sdkconfig" -DESP_PLATFORM=1 -DCCACHE_ENABLE=0
cmake --build build_xiao_c3
cmake -S . -B build_supermini_c3 -G Ninja -DIDF_TARGET=esp32c3 "-DSDKCONFIG=$PWD/build_supermini_c3/sdkconfig" "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.supermini" -DESP_PLATFORM=1 -DCCACHE_ENABLE=0
cmake --build build_supermini_c3
Remove-Item Env:IDF_TARGET
```

## Flash and bench-check

Run from the folder for your board, either `build_xiao_c3` or
`build_supermini_c3`. Replace COM4 with the C3 port.

```powershell
& 'C:\Espressif\python_env\idf5.0_py3.11_env\Scripts\python.exe' 'C:\Espressif\frameworks\esp-idf-v5.0.7\components\esptool_py\esptool\esptool.py' --chip esp32c3 -p COM4 -b 115200 --before default_reset --after hard_reset write_flash '@flash_args'
py -m serial.tools.miniterm COM4 115200 --raw
```

With the props removed, check boot, IMU detection, attitude axes, motor
order, battery reading, and control-link failsafe before testing flight.
