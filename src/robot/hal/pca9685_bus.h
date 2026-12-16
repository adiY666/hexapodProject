#pragma once
#include <Adafruit_PWMServoDriver.h>
#include <Wire.h>
#include "hal_interfaces.h"
#include "joint_mapper.h"

namespace hexapod::hal {

    class Pca9685ServoBus : public IServoBus {
    public:
        Pca9685ServoBus(TwoWire& wire, const JointMapper::ConfigArray& configs);

        bool init() override;
        void writeAll(const ServoTicks& ticks) override;
        void disableAll() override;

        // Single-channel helper used by CalibrationCli
        void writeSingle(uint8_t board_idx, uint8_t channel, uint16_t ticks);

    private:
        TwoWire& wire_;
        const JointMapper::ConfigArray& configs_;
        Adafruit_PWMServoDriver boards_[3];
        bool initialized_ = false;
    };

}
