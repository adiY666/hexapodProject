#include "pca9685_bus.h"
#include "pins.h"

namespace hexapod::hal {

    Pca9685ServoBus::Pca9685ServoBus(TwoWire& wire, const JointMapper::ConfigArray& configs)
        : wire_(wire),
          configs_(configs),
          boards_{
        Adafruit_PWMServoDriver(Pins::PCA_ADDR_FRONT, wire),
        Adafruit_PWMServoDriver(Pins::PCA_ADDR_MIDDLE, wire),
        Adafruit_PWMServoDriver(Pins::PCA_ADDR_REAR, wire)
    } {}

    bool Pca9685ServoBus::init() {
        wire_.begin(Pins::PCA_SDA, Pins::PCA_SCL, 400000);
        for (int b = 0; b < 3; ++b) {
            if (!boards_[b].begin()) {
                return false;
            }
            boards_[b].setOscillatorFrequency(27000000);
            boards_[b].setPWMFreq(50.0f);
        }
        initialized_ = true;
        return true;
    }

    void Pca9685ServoBus::writeAll(const ServoTicks& ticks) {
        if (!initialized_) return;
        for (int i = 0; i < kActDim; ++i) {
            const uint8_t b  = configs_[i].board_idx;
            const uint8_t ch = configs_[i].channel;
            if (b < 3 && ch < 16) {
                boards_[b].setPWM(ch, 0, ticks[i]);
            }
        }
    }

    void Pca9685ServoBus::disableAll() {
        if (!initialized_) return;
        for (int b = 0; b < 3; ++b) {
            for (uint8_t ch = 0; ch < 16; ++ch) {
                boards_[b].setPWM(ch, 0, 4096); // Full OFF bit in PCA9685
            }
        }
    }

    void Pca9685ServoBus::writeSingle(uint8_t board_idx, uint8_t channel, uint16_t ticks) {
        if (!initialized_ || board_idx >= 3 || channel >= 16) return;
        boards_[board_idx].setPWM(channel, 0, ticks);
    }

}
