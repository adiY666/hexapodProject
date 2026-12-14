#include "joint_mapper.h"
#include <cmath>

namespace hexapod {

JointMapper::ConfigArray JointMapper::makeDefaultConfigs() {
    ConfigArray cfg{};

    // Board mapping: 0=Front (RF,LF), 1=Middle (RM,LM), 2=Rear (RR,LR)
    constexpr uint8_t kLegBoard[kNumLegs]  = {0, 1, 2, 0, 1, 2};
    constexpr uint8_t kLegOffset[kNumLegs] = {0, 0, 0, 3, 3, 3};

    // Match Colab Cell 3 ACTION_SCALE_LIST and joint limits
    constexpr float kScale[kJointsPerLeg]  = {0.55f, 0.75f, 0.80f};
    constexpr float kMinRad[kJointsPerLeg] = {-0.60f, -0.85f, -0.85f};
    constexpr float kMaxRad[kJointsPerLeg] = { 0.60f,  0.85f,  1.25f};

    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int j = 0; j < kJointsPerLeg; ++j) {
            const int idx = leg * kJointsPerLeg + j;
            JointConfig c{};
            c.board_idx    = kLegBoard[leg];
            c.channel      = static_cast<uint8_t>(kLegOffset[leg] + j);
            c.action_scale = kScale[j];
            c.min_rad      = kMinRad[j];
            c.max_rad      = kMaxRad[j];
            c.direction    = 1.0f; // Flip to -1.0f per joint during physical calibration
            c.zero_us      = 1500.0f;
            cfg[idx]       = c;
        }
    }
    return cfg;
}

JointMapper::JointMapper(const ConfigArray& configs, float max_rad_per_sec)
    : configs_(configs), max_rad_per_sec_(max_rad_per_sec) {
    last_angles_.fill(0.0f);
}

void JointMapper::reset(const JointAngles& initial_angles) {
    last_angles_ = initial_angles;
}

float JointMapper::clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

JointAngles JointMapper::actionToAngles(const ActionVector& action, float dt) {
    JointAngles out{};
    const float max_step = (max_rad_per_sec_ > 0.0f && dt > 0.0f)
                               ? (max_rad_per_sec_ * dt)
                               : 100.0f;

    for (int i = 0; i < kActDim; ++i) {
        const auto& c = configs_[i];
        float target = clampf(action[i], -1.0f, 1.0f) * c.action_scale;
        target = clampf(target, c.min_rad, c.max_rad);
        target = clampf(target, last_angles_[i] - max_step, last_angles_[i] + max_step);
        out[i] = target;
    }
    last_angles_ = out;
    return out;
}

uint16_t JointMapper::pulseUsToTicks(float pulse_us) const {
    const float clamped = clampf(pulse_us, 500.0f, 2500.0f);
    // PCA9685 12-bit resolution (4096 counts) over 20,000 us (50 Hz)
    const long ticks = std::lround(clamped * 4096.0f / 20000.0f);
    return static_cast<uint16_t>(ticks < 0 ? 0 : (ticks > 4095 ? 4095 : ticks));
}

ServoTicks JointMapper::anglesToTicks(const JointAngles& angles) const {
    ServoTicks ticks{};
    for (int i = 0; i < kActDim; ++i) {
        const auto& c = configs_[i];
        const float rad = clampf(angles[i], c.min_rad, c.max_rad);
        const float pulse_us = clampf(c.zero_us + c.direction * rad * c.us_per_rad,
                                      c.min_us, c.max_us);
        ticks[i] = pulseUsToTicks(pulse_us);
    }
    return ticks;
}

ServoTicks JointMapper::actionToTicks(const ActionVector& action, float dt) {
    return anglesToTicks(actionToAngles(action, dt));
}

}
