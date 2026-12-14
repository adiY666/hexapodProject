#pragma once
#include <cstdint>

namespace Pins {
    // I2C0: 3x PCA9685 Servo Drivers (400 kHz)
    constexpr int PCA_SDA = 8;
    constexpr int PCA_SCL = 9;
    constexpr uint8_t PCA_ADDR_FRONT  = 0x40; // RF + LF (6 servos)
    constexpr uint8_t PCA_ADDR_MIDDLE = 0x41; // RM + LM (6 servos)
    constexpr uint8_t PCA_ADDR_REAR   = 0x42; // RR + LR (6 servos)

    // I2C1: Dedicated BNO085 IMU Bus (isolated from PCA9685 traffic)
    constexpr int IMU_SDA = 4;
    constexpr int IMU_SCL = 5;
    constexpr int IMU_RST = 6;
    constexpr int IMU_INT = 7;

    // SPI (FSPI): nRF24L01 Radio via 5V Socket Adapter
    constexpr int NRF_CSN  = 10;
    constexpr int NRF_MOSI = 11;
    constexpr int NRF_SCK  = 12;
    constexpr int NRF_MISO = 13;
    constexpr int NRF_CE   = 14;

    // UART1: XIAO ESP32-S3 Sense Vision Co-Processor (cross TX <-> RX)
    constexpr int CAM_TX = 17; // To XIAO RX
    constexpr int CAM_RX = 18; // To XIAO TX

    // Foot Limit Switches (CYT1073, INPUT_PULLUP, active LOW)
    // Order matches simulation LEG_SPECS: RF, RM, RR, LF, LM, LR
    constexpr int FOOT_SWITCH[6] = {1, 2, 15, 16, 21, 38};
}
