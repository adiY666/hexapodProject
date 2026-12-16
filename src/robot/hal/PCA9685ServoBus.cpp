#include "PCA9685ServoBus.h"

#include "Pins.h"

namespace hexapod::hal {

    PCA9685ServoBus::PCA9685ServoBus(TwoWire& wire, const JointMapper::ConfigArray& configs)
        : wire(wire),
          configs(configs),
          boards{{
              Adafruit_PWMServoDriver(pins::PCA_ADDRESS_FRONT, wire),
              Adafruit_PWMServoDriver(pins::PCA_ADDRESS_MIDDLE, wire),
              Adafruit_PWMServoDriver(pins::PCA_ADDRESS_REAR, wire)
          }} {
    }

    bool PCA9685ServoBus::init() {
        wire.begin(pins::PCA_SDA, pins::PCA_SCL, I2C_CLOCK_HZ);
        for (size_t board = 0; board < NUM_BOARDS; ++board) {
            if (!boards[board].begin())
                return false;
            boards[board].setOscillatorFrequency(OSCILLATOR_FREQUENCY_HZ);
            boards[board].setPWMFreq(SERVO_PWM_FREQUENCY_HZ);
        }
        initialized = true;
        return true;
    }

    void PCA9685ServoBus::writeAll(const ServoTicks& ticks) {
        if (!initialized)
            return;
        for (int i = 0; i < ACTION_DIM; ++i) {
            const uint8_t boardIndex = configs[i].boardIndex;
            const uint8_t channel = configs[i].channel;
            if (boardIndex < NUM_BOARDS && channel < CHANNELS_PER_BOARD)
                boards[boardIndex].setPWM(channel, PWM_ON_TICK, ticks[i]);
        }
    }

    void PCA9685ServoBus::disableAll() {
        if (!initialized)
            return;
        for (size_t board = 0; board < NUM_BOARDS; ++board) {
            for (uint8_t channel = 0; channel < CHANNELS_PER_BOARD; ++channel) {
                boards[board].setPWM(channel, PWM_ON_TICK, PWM_FULL_OFF_TICK);
            }
        }
    }

    void PCA9685ServoBus::writeSingle(uint8_t boardIndex, uint8_t channel, uint16_t ticks) {
        if (!initialized || boardIndex >= NUM_BOARDS || channel >= CHANNELS_PER_BOARD)
            return;
        boards[boardIndex].setPWM(channel, PWM_ON_TICK, ticks);
    }

}
