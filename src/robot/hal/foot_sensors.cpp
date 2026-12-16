#include "foot_sensors.h"
#include <Arduino.h>
#include "pins.h"

namespace hexapod::hal {

    GpioFootSensors::GpioFootSensors(uint32_t debounce_ms)
        : debounce_ms_(debounce_ms) {}

    bool GpioFootSensors::init() {
        for (int i = 0; i < kNumLegs; ++i) {
            pinMode(Pins::FOOT_SWITCH[i], INPUT_PULLUP);
            const bool pressed = (digitalRead(Pins::FOOT_SWITCH[i]) == LOW);
            raw_state_[i] = pressed;
            stable_state_[i] = pressed;
            last_change_ms_[i] = 0;
        }
        return true;
    }

    FootTouch GpioFootSensors::read(uint32_t now_ms) {
        FootTouch out{};
        for (int i = 0; i < kNumLegs; ++i) {
            const bool sample = (digitalRead(Pins::FOOT_SWITCH[i]) == LOW);
            if (sample != raw_state_[i]) {
                raw_state_[i] = sample;
                last_change_ms_[i] = now_ms;
            }
            if ((now_ms - last_change_ms_[i]) >= debounce_ms_) {
                stable_state_[i] = raw_state_[i];
            }
            out[i] = stable_state_[i] ? 1.0f : 0.0f;
        }
        return out;
    }

}
