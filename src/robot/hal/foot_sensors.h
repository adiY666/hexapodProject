#pragma once
#include "../../../lib/hexapod_core/hal_interfaces.h"

namespace hexapod::hal {

    class GpioFootSensors : public IFootSensors {
    public:
        explicit GpioFootSensors(uint32_t debounce_ms = 8);

        bool init() override;
        FootTouch read(uint32_t now_ms) override;

    private:
        uint32_t debounce_ms_;
        bool raw_state_[kNumLegs]{};
        bool stable_state_[kNumLegs]{};
        uint32_t last_change_ms_[kNumLegs]{};
    };

}
