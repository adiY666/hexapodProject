#pragma once
#include <RF24.h>
#include <SPI.h>
#include "hal_interfaces.h"

namespace hexapod::hal {

    class Nrf24Link : public ICommandSource {
    public:
        Nrf24Link(SPIClass& spi, uint64_t pipe_addr = 0xE8E8F0F0E1LL);

        bool init() override;
        VelocityCmd poll(uint32_t now_ms) override;

    private:
        SPIClass& spi_;
        uint64_t pipe_addr_;
        RF24 radio_;
        VelocityCmd latest_{};
    };

}
