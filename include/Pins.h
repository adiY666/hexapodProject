#pragma once

#include <array>
#include <cstdint>

namespace pins {

    constexpr int FOOT_SWITCH_COUNT = 6;

    constexpr int PCA_SDA = 8;
    constexpr int PCA_SCL = 9;
    constexpr uint8_t PCA_ADDRESS_FRONT = 0x40;
    constexpr uint8_t PCA_ADDRESS_MIDDLE = 0x41;
    constexpr uint8_t PCA_ADDRESS_REAR = 0x42;

    constexpr int IMU_SDA = 4;
    constexpr int IMU_SCL = 5;
    constexpr int IMU_RST = 6;
    constexpr int IMU_INT = 7;

    constexpr int NRF_CSN = 10;
    constexpr int NRF_MOSI = 11;
    constexpr int NRF_SCK = 12;
    constexpr int NRF_MISO = 13;
    constexpr int NRF_CE = 14;

    constexpr int CAM_TX = 17;
    constexpr int CAM_RX = 18;

    /**
     * Active-low GPIO pins for the six foot limit switches, ordered as RF, RM, RR, LF, LM, LR.
     */
    constexpr std::array<int, FOOT_SWITCH_COUNT> FOOT_SWITCH_PINS = {1, 2, 15, 16, 21, 38};

}
