#include "GPIOFootSensors.h"

#include <Arduino.h>
#include "Pins.h"

namespace hexapod::hal {

    GPIOFootSensors::GPIOFootSensors(uint32_t debounceMillis)
        : debounceMillis(debounceMillis) {
    }

    bool GPIOFootSensors::init() {
        for (int i = 0; i < NUM_LEGS; ++i) {
            pinMode(pins::FOOT_SWITCH_PINS[i], INPUT_PULLUP);
            const bool pressed = (digitalRead(pins::FOOT_SWITCH_PINS[i]) == LOW);
            rawState[i] = pressed;
            stableState[i] = pressed;
            lastChangeMillis[i] = 0;
        }
        return true;
    }

    FootTouch GPIOFootSensors::read(uint32_t nowMillis) {
        FootTouch output{};
        for (int i = 0; i < NUM_LEGS; ++i) {
            const bool sample = (digitalRead(pins::FOOT_SWITCH_PINS[i]) == LOW);
            if (sample != rawState[i]) {
                rawState[i] = sample;
                lastChangeMillis[i] = nowMillis;
            }
            if ((nowMillis - lastChangeMillis[i]) >= debounceMillis)
                stableState[i] = rawState[i];
            output[i] = stableState[i] ? CONTACT_ACTIVE_VALUE : CONTACT_INACTIVE_VALUE;
        }
        return output;
    }

}
