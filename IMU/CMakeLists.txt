cmake_minimum_required(VERSION 3.16)

# Keep BLE code in BT_demo while building it into the IMU firmware.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../BT_demo/esp_ble")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(mpu6050_imu)
