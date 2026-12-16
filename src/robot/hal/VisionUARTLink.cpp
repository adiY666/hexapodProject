#include "VisionUARTLink.h"

#include <cstring>
#include "Pins.h"

namespace hexapod::hal {

    VisionUARTLink::VisionUARTLink(HardwareSerial& serial)
        : serial(serial) {
    }

    bool VisionUARTLink::init() {
        serial.begin(UART_BAUD_RATE, SERIAL_8N1, pins::CAM_RX, pins::CAM_TX);
        return true;
    }

    VisionObstacle VisionUARTLink::poll(uint32_t nowMillis) {
        while (serial.available() > 0) {
            const uint8_t byte = static_cast<uint8_t>(serial.read());
            if (rxIndex == 0 && byte != protocol::SYNC_BYTE)
                continue;
            rxBuffer[rxIndex++] = byte;
            if (rxIndex == sizeof(protocol::VisionPacket)) {
                protocol::VisionPacket packet{};
                std::memcpy(&packet, rxBuffer.data(), sizeof(packet));
                rxIndex = 0;
                if (protocol::validate(packet)) {
                    latest.mask = packet.mask;
                    latest.turnBias = packet.turnBias;
                    latest.valid = true;
                    latest.timestampMillis = nowMillis;
                }
            }
        }
        return latest;
    }

}
