#include "vision_uart.h"
#include <cstring>
#include "pins.h"

namespace hexapod::hal {

    VisionUartLink::VisionUartLink(HardwareSerial& serial)
        : serial_(serial) {}

    bool VisionUartLink::init() {
        serial_.begin(115200, SERIAL_8N1, Pins::CAM_RX, Pins::CAM_TX);
        return true;
    }

    VisionObstacle VisionUartLink::poll(uint32_t now_ms) {
        while (serial_.available() > 0) {
            const uint8_t byte = static_cast<uint8_t>(serial_.read());
            if (rx_idx_ == 0 && byte != proto::kSyncByte) {
                continue;
            }
            rx_buf_[rx_idx_++] = byte;
            if (rx_idx_ == sizeof(proto::VisionPacket)) {
                proto::VisionPacket pkt{};
                std::memcpy(&pkt, rx_buf_, sizeof(pkt));
                rx_idx_ = 0;
                if (proto::validate(pkt)) {
                    latest_.mask         = pkt.mask;
                    latest_.turn_bias    = pkt.turn_bias;
                    latest_.valid        = true;
                    latest_.timestamp_ms = now_ms;
                }
            }
        }
        return latest_;
    }

}
