#pragma once

#include <RF24.h>
#include <SPI.h>
#include "HALInterfaces.h"

namespace hexapod::hal {

    /**
     * An nRF24L01 radio receiver that validates binary command packets over SPI.
     *
     * @author Adi
     */
    class NRF24Link : public ICommandSource {

    public:
        static constexpr uint64_t DEFAULT_PIPE_ADDRESS = 0xE8E8F0F0E1LL;
        static constexpr uint8_t RADIO_CHANNEL = 108;
        static constexpr uint8_t READING_PIPE_INDEX = 1;

        /**
         * Constructs an NRF24Link bound to an SPI bus and reading pipe address.
         *
         * @param spi         SPI bus instance connected to the nRF24L01 module
         * @param pipeAddress 40-bit radio pipe address shared with the transmitter
         */
        NRF24Link(SPIClass& spi, uint64_t pipeAddress = DEFAULT_PIPE_ADDRESS);

        /**
         * Initializes the SPI bus and configures the nRF24L01 transceiver for listening on this NRF24Link.
         *
         * @return true if the radio module responded and entered receive mode
         */
        bool init() override;

        /**
         * Reads all queued radio packets and updates the latest valid command on this NRF24Link.
         *
         * @param nowMillis current monotonic timestamp in milliseconds
         * @return latest validated velocity command
         */
        VelocityCommand poll(uint32_t nowMillis) override;

    private:
        SPIClass& spi;
        uint64_t pipeAddress;
        RF24 radio;
        VelocityCommand latest{};
    };

}
