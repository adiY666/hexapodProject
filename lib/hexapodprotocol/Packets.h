#pragma once

#include <cstddef>
#include <cstdint>

namespace hexapod::protocol {

constexpr uint8_t SYNC_BYTE = 0xAA;
constexpr uint8_t CRC8_INIT = 0x00;
constexpr uint8_t CRC8_MSB_MASK = 0x80;
constexpr uint8_t CRC8_POLYNOMIAL = 0x07;
constexpr uint8_t CRC8_BIT_SHIFT = 1;
constexpr int BITS_PER_BYTE = 8;
constexpr size_t CRC_FIELD_SIZE = 1;

constexpr uint8_t RADIO_FLAG_ESTOP = 0x01;
constexpr uint8_t RADIO_FLAG_CLEAR_ESTOP = 0x02;

/**
 * Computes an 8-bit CRC checksum over a byte buffer using polynomial 0x07.
 *
 * @param data   pointer to the byte buffer
 * @param length number of bytes to include in the checksum
 * @return computed 8-bit CRC value
 */
inline uint8_t computeCRC8(const uint8_t* data, size_t length) {
    uint8_t crc = CRC8_INIT;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < BITS_PER_BYTE; ++bit) {
            crc = (crc & CRC8_MSB_MASK)
                ? static_cast<uint8_t>((crc << CRC8_BIT_SHIFT) ^ CRC8_POLYNOMIAL)
                : static_cast<uint8_t>(crc << CRC8_BIT_SHIFT);
        }
    }
    return crc;
}

#pragma pack(push, 1)

/**
 * A packed radio command frame sent from the handheld nRF24L01 transmitter to the main controller.
 *
 * @author Adi
 */
struct RadioCommandPacket {

    uint8_t sync = SYNC_BYTE;
    uint8_t sequence = 0;
    float velocityX = 0.0f;
    float velocityY = 0.0f;
    float yawRate = 0.0f;
    uint8_t flags = 0;
    uint8_t crc = 0;
};

/**
 * A packed obstacle detection frame sent from the XIAO ESP32-S3 Sense coprocessor over UART.
 *
 * @author Adi
 */
struct VisionPacket {

    uint8_t sync = SYNC_BYTE;
    uint8_t mask = 0;
    float turnBias = 0.0f;
    uint8_t confidence = 0;
    uint8_t crc = 0;
};

#pragma pack(pop)

/**
 * Populates the sync header and CRC-8 field of a RadioCommandPacket prior to transmission.
 *
 * @param packet packet to finalize
 */
inline void finalize(RadioCommandPacket& packet) {
    packet.sync = SYNC_BYTE;
    packet.crc = computeCRC8(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet) - CRC_FIELD_SIZE);
}

/**
 * Verifies the sync header and CRC-8 checksum of a received RadioCommandPacket.
 *
 * @param packet packet to validate
 * @return true if the sync byte and checksum are valid
 */
inline bool validate(const RadioCommandPacket& packet) {
    if (packet.sync != SYNC_BYTE)
        return false;
    return packet.crc == computeCRC8(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet) - CRC_FIELD_SIZE);
}

/**
 * Populates the sync header and CRC-8 field of a VisionPacket prior to transmission.
 *
 * @param packet packet to finalize
 */
inline void finalize(VisionPacket& packet) {
    packet.sync = SYNC_BYTE;
    packet.crc = computeCRC8(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet) - CRC_FIELD_SIZE);
}

/**
 * Verifies the sync header and CRC-8 checksum of a received VisionPacket.
 *
 * @param packet packet to validate
 * @return true if the sync byte and checksum are valid
 */
inline bool validate(const VisionPacket& packet) {
    if (packet.sync != SYNC_BYTE)
        return false;
    return packet.crc == computeCRC8(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet) - CRC_FIELD_SIZE);
}

}
