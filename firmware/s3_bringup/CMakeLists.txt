# Bring-up de la ESP32-S3 del robot: IMU, encoders, sonares, motores y servos por USB (sin micro-ROS).
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(s3_bringup)
