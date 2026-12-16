#include "NRF24Link.h"

#include "Packets.h"
#include "Pins.h"

namespace hexapod::hal {

    NRF24Link::NRF24Link(SPIClass& spi, uint64_t pipeAddress)
        : spi(spi), pipeAddress(pipeAddress), radio(pins::NRF_CE, pins::NRF_CSN) {
    }

    bool NRF24Link::init() {
        spi.begin(pins::NRF_SCK, pins::NRF_MISO, pins::NRF_MOSI, pins::NRF_CSN);
        if (!radio.begin(&spi))
            return false;
        radio.setPALevel(RF24_PA_LOW);
        radio.setDataRate(RF24_250KBPS);
        radio.setChannel(RADIO_CHANNEL);
        radio.setPayloadSize(sizeof(protocol::RadioCommandPacket));
        radio.openReadingPipe(READING_PIPE_INDEX, pipeAddress);
        radio.startListening();
        return true;
    }

    VelocityCommand NRF24Link::poll(uint32_t nowMillis) {
        while (radio.available()) {
            protocol::RadioCommandPacket packet{};
            radio.read(&packet, sizeof(packet));
            if (protocol::validate(packet)) {
                latest.velocityX = packet.velocityX;
                latest.velocityY = packet.velocityY;
                latest.yawRate = packet.yawRate;
                latest.estop = (packet.flags & protocol::RADIO_FLAG_ESTOP) != 0;
                latest.valid = true;
                latest.timestampMillis = nowMillis;
            }
        }
        return latest;
    }

}
