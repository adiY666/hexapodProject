#pragma once
#include <cstddef>
#include <cstdint>

namespace hexapod::proto {

    constexpr uint8_t kSyncByte = 0xAA;

    inline uint8_t crc8(const uint8_t* data, size_t len) {
        uint8_t crc = 0x00;
        for (size_t i = 0; i < len; ++i) {
            crc ^= data[i];
            for (int b = 0; b < 8; ++b) {
                crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                                   : static_cast<uint8_t>(crc << 1);
            }
        }
        return crc;
    }

#pragma pack(push, 1)

    // Sent by handheld nRF24L01 controller -> main ESP32-S3 (16 bytes, fits easily in 32-byte payload)
    struct RadioCmdPacket {
        uint8_t sync       = kSyncByte;
        uint8_t seq        = 0;
        float vx           = 0.0f; // m/s
        float vy           = 0.0f; // m/s
        float yaw_rate     = 0.0f; // rad/s
        uint8_t flags      = 0;    // bit0 = estop, bit1 = clear_estop
        uint8_t crc        = 0;
    };

    // Sent by XIAO ESP32-S3 Sense -> main ESP32-S3 over UART1 (8 bytes)
    struct VisionPacket {
        uint8_t sync       = kSyncByte;
        uint8_t mask       = 0;    // bit0 = left, bit1 = center, bit2 = right
        float turn_bias    = 0.0f; // [-1.0, 1.0] rad/s steering suggestion
        uint8_t confidence = 0;    // 0..100
        uint8_t crc        = 0;
    };

#pragma pack(pop)

    inline void finalize(RadioCmdPacket& pkt) {
        pkt.sync = kSyncByte;
        pkt.crc = crc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
    }

    inline bool validate(const RadioCmdPacket& pkt) {
        if (pkt.sync != kSyncByte) return false;
        return pkt.crc == crc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
    }

    inline void finalize(VisionPacket& pkt) {
        pkt.sync = kSyncByte;
        pkt.crc = crc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
    }

    inline bool validate(const VisionPacket& pkt) {
        if (pkt.sync != kSyncByte) return false;
        return pkt.crc == crc8(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
    }

}
