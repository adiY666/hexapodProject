#pragma once
#include <Adafruit_BNO08x.h>
#include <Wire.h>
#include "../../../lib/hexapod_core/hal_interfaces.h"

namespace hexapod::hal {

    class Bno085Imu : public IImu {
    public:
        explicit Bno085Imu(TwoWire& wire, uint8_t i2c_addr = 0x4A);

        bool init() override;
        ImuData read(uint32_t now_ms) override;

        // Captures current roll/pitch as level zero-offset during calibration
        void tare();

    private:
        bool enableReports();
        static void quatToRollPitch(float qw, float qx, float qy, float qz,
                                    float& roll, float& pitch);

        TwoWire& wire_;
        uint8_t addr_;
        Adafruit_BNO08x bno_;
        sh2_SensorValue_t sensor_value_{};

        ImuData latest_{};
        float roll_offset_  = 0.0f;
        float pitch_offset_ = 0.0f;
    };

}
