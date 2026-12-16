#pragma once

#include <array>
#include "HALInterfaces.h"

namespace hexapod::hal {

    /**
     * A debounced GPIO driver for the six active-low CYT1073 foot contact switches.
     *
     * @author Adi
     */
    class GPIOFootSensors : public IFootSensors {

    public:
        static constexpr uint32_t DEFAULT_DEBOUNCE_MILLIS = 8;
        static constexpr float CONTACT_ACTIVE_VALUE = 1.0f;
        static constexpr float CONTACT_INACTIVE_VALUE = 0.0f;

        /**
         * Constructs a GPIOFootSensors driver with the specified debounce interval.
         *
         * @param debounceMillis minimum stable duration in milliseconds before accepting a transition
         */
        explicit GPIOFootSensors(uint32_t debounceMillis = DEFAULT_DEBOUNCE_MILLIS);

        /**
         * Configures all six foot switch GPIO pins as pull-up inputs and samples initial states on this GPIOFootSensors.
         *
         * @return true once all GPIO pins are configured
         */
        bool init() override;

        /**
         * Samples and debounces all six foot contact switches on this GPIOFootSensors.
         *
         * @param nowMillis current monotonic timestamp in milliseconds
         * @return debounced binary contact values ordered as RF, RM, RR, LF, LM, LR
         */
        FootTouch read(uint32_t nowMillis) override;

    private:
        uint32_t debounceMillis;
        std::array<bool, NUM_LEGS> rawState{};
        std::array<bool, NUM_LEGS> stableState{};
        std::array<uint32_t, NUM_LEGS> lastChangeMillis{};
    };

}
