#include "nrf24_link.h"
#include "../lib/hexapod_protocol/packets.h"
#include "pins.h"

namespace hexapod::hal {

    Nrf24Link::Nrf24Link(SPIClass& spi, uint64_t pipe_addr)
        : spi_(spi), pipe_addr_(pipe_addr), radio_(Pins::NRF_CE, Pins::NRF_CSN) {}

    bool Nrf24Link::init() {
        spi_.begin(Pins::NRF_SCK, Pins::NRF_MISO, Pins::NRF_MOSI, Pins::NRF_CSN);
        if (!radio_.begin(&spi_)) {
            return false;
        }
        radio_.setPALevel(RF24_PA_LOW);
        radio_.setDataRate(RF24_250KBPS);
        radio_.setChannel(108);
        radio_.setPayloadSize(sizeof(proto::RadioCmdPacket));
        radio_.openReadingPipe(1, pipe_addr_);
        radio_.startListening();
        return true;
    }

    VelocityCmd Nrf24Link::poll(uint32_t now_ms) {
        while (radio_.available()) {
            proto::RadioCmdPacket pkt{};
            radio_.read(&pkt, sizeof(pkt));
            if (proto::validate(pkt)) {
                latest_.vx           = pkt.vx;
                latest_.vy           = pkt.vy;
                latest_.yaw_rate     = pkt.yaw_rate;
                latest_.estop        = (pkt.flags & 0x01) != 0;
                latest_.valid        = true;
                latest_.timestamp_ms = now_ms;
            }
        }
        return latest_;
    }

}
