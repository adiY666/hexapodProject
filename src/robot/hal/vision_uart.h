#pragma once
#include <HardwareSerial.h>
#include "hal_interfaces.h"
#include "packets.h"

namespace hexapod::hal {

    class VisionUartLink : public IVisionSource {
    public:
        explicit VisionUartLink(HardwareSerial& serial);

        bool init() override;
        VisionObstacle poll(uint32_t now_ms) override;

    private:
        HardwareSerial& serial_;
        uint8_t rx_buf_[sizeof(proto::VisionPacket)]{};
        size_t rx_idx_ = 0;
        VisionObstacle latest_{};
    };

}
