#pragma once

#include <HardwareSerial.h>
#include <array>
#include <cstddef>
#include "HALInterfaces.h"
#include "Packets.h"

namespace hexapod::hal {

    /**
     * A UART link receiver that parses CRC-validated obstacle packets from the XIAO vision coprocessor.
     *
     * @author Adi
     */
    class VisionUARTLink : public IVisionSource {

    public:
        static constexpr uint32_t UART_BAUD_RATE = 115200;

        /**
         * Constructs a VisionUARTLink bound to a hardware serial port.
         *
         * @param serial hardware UART instance wired to the vision coprocessor
         */
        explicit VisionUARTLink(HardwareSerial& serial);

        /**
         * Initializes the hardware UART peripheral for this VisionUARTLink.
         *
         * @return true once the UART peripheral is started
         */
        bool init() override;

        /**
         * Drains incoming UART bytes and parses complete validated packets on this VisionUARTLink.
         *
         * @param nowMillis current monotonic timestamp in milliseconds
         * @return latest validated vision obstacle sample
         */
        VisionObstacle poll(uint32_t nowMillis) override;

    private:
        HardwareSerial& serial;
        std::array<uint8_t, sizeof(protocol::VisionPacket)> rxBuffer{};
        size_t rxIndex = 0;
        VisionObstacle latest{};
    };

}
