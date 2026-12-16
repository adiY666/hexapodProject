#pragma once
#include "robot_types.h"

namespace hexapod {

    class JointMapper {
    public:
        using ConfigArray = std::array<JointConfig, kActDim>;

        static ConfigArray makeDefaultConfigs();

        explicit JointMapper(const ConfigArray& configs = makeDefaultConfigs(),
                             float max_rad_per_sec = 6.0f);

        void reset(const JointAngles& initial_angles = JointAngles{});

        // Maps normalized policy action [-1, 1] -> scaled, clamped, slew-limited radians.
        JointAngles actionToAngles(const ActionVector& action, float dt = kControlDt);

        // Converts joint radians -> 12-bit PCA9685 ticks (50 Hz = 20,000 us period).
        ServoTicks anglesToTicks(const JointAngles& angles) const;

        // Convenience helper: action -> ticks in one call.
        ServoTicks actionToTicks(const ActionVector& action, float dt = kControlDt);

        uint16_t pulseUsToTicks(float pulse_us) const;
        JointConfig& jointConfig(int idx) { return configs_[idx]; }
        const JointConfig& jointConfig(int idx) const { return configs_[idx]; }
        const ConfigArray& configs() const { return configs_; }

    private:
        static float clampf(float x, float lo, float hi);

        ConfigArray configs_;
        float max_rad_per_sec_;
        JointAngles last_angles_{};
    };

}
