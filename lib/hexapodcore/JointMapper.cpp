#include "JointMapper.h"

#include <cmath>

namespace hexapod {

JointMapper::JointMapper(const ConfigArray& configs, float maxRadiansPerSecond)
    : configs(configs), maxRadiansPerSecond(maxRadiansPerSecond) {
    lastAngles.fill(0.0f);
}

JointMapper::ConfigArray JointMapper::makeDefaultConfigs() {
    ConfigArray configArray{};

    constexpr std::array<uint8_t, NUM_LEGS> LEG_BOARDS = {
        BOARD_FRONT, BOARD_MIDDLE, BOARD_REAR, BOARD_FRONT, BOARD_MIDDLE, BOARD_REAR
    };
    constexpr std::array<uint8_t, NUM_LEGS> LEG_CHANNEL_OFFSETS = {
        RIGHT_LEG_CHANNEL_OFFSET,
        RIGHT_LEG_CHANNEL_OFFSET,
        RIGHT_LEG_CHANNEL_OFFSET,
        LEFT_LEG_CHANNEL_OFFSET,
        LEFT_LEG_CHANNEL_OFFSET,
        LEFT_LEG_CHANNEL_OFFSET
    };
    constexpr std::array<float, JOINTS_PER_LEG> JOINT_SCALES = {
        COXA_ACTION_SCALE, FEMUR_ACTION_SCALE, TIBIA_ACTION_SCALE
    };
    constexpr std::array<float, JOINTS_PER_LEG> JOINT_MIN_RADIANS = {
        COXA_MIN_RADIANS, FEMUR_MIN_RADIANS, TIBIA_MIN_RADIANS
    };
    constexpr std::array<float, JOINTS_PER_LEG> JOINT_MAX_RADIANS = {
        COXA_MAX_RADIANS, FEMUR_MAX_RADIANS, TIBIA_MAX_RADIANS
    };

    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        for (int joint = 0; joint < JOINTS_PER_LEG; ++joint) {
            const int index = leg * JOINTS_PER_LEG + joint;
            JointConfig config{};
            config.boardIndex = LEG_BOARDS[leg];
            config.channel = static_cast<uint8_t>(LEG_CHANNEL_OFFSETS[leg] + joint);
            config.actionScale = JOINT_SCALES[joint];
            config.minRadians = JOINT_MIN_RADIANS[joint];
            config.maxRadians = JOINT_MAX_RADIANS[joint];
            config.direction = DEFAULT_JOINT_DIRECTION;
            config.zeroMicros = DEFAULT_JOINT_ZERO_MICROS;
            configArray[index] = config;
        }
    }
    return configArray;
}

void JointMapper::reset(const JointAngles& initialAngles) {
    lastAngles = initialAngles;
}

JointAngles JointMapper::actionToAngles(const ActionVector& action, float dtSeconds) {
    JointAngles output{};
    const float maxStep = (maxRadiansPerSecond > 0.0f && dtSeconds > 0.0f)
        ? (maxRadiansPerSecond * dtSeconds)
        : UNLIMITED_STEP_RADIANS;

    for (int i = 0; i < ACTION_DIM; ++i) {
        const JointConfig& config = configs[i];
        float target = clampFloat(action[i], MIN_ACTION, MAX_ACTION) * config.actionScale;
        target = clampFloat(target, config.minRadians, config.maxRadians);
        target = clampFloat(target, lastAngles[i] - maxStep, lastAngles[i] + maxStep);
        output[i] = target;
    }
    lastAngles = output;
    return output;
}

ServoTicks JointMapper::anglesToTicks(const JointAngles& angles) const {
    ServoTicks ticks{};
    for (int i = 0; i < ACTION_DIM; ++i) {
        const JointConfig& config = configs[i];
        const float radians = clampFloat(angles[i], config.minRadians, config.maxRadians);
        const float pulseMicros = clampFloat(
            config.zeroMicros + config.direction * radians * config.microsPerRadian,
            config.minMicros,
            config.maxMicros
        );
        ticks[i] = pulseMicrosToTicks(pulseMicros);
    }
    return ticks;
}

ServoTicks JointMapper::actionToTicks(const ActionVector& action, float dtSeconds) {
    return anglesToTicks(actionToAngles(action, dtSeconds));
}

uint16_t JointMapper::pulseMicrosToTicks(float pulseMicros) const {
    const float clampedMicros = clampFloat(pulseMicros, ABSOLUTE_MIN_PULSE_MICROS, ABSOLUTE_MAX_PULSE_MICROS);
    const long ticks = std::lround(clampedMicros * PCA9685_RESOLUTION_COUNTS / SERVO_PWM_PERIOD_MICROS);
    if (ticks < MIN_PWM_TICK)
        return static_cast<uint16_t>(MIN_PWM_TICK);
    if (ticks > MAX_PWM_TICK)
        return static_cast<uint16_t>(MAX_PWM_TICK);
    return static_cast<uint16_t>(ticks);
}

float JointMapper::clampFloat(float value, float minValue, float maxValue) {
    if (value < minValue)
        return minValue;
    if (value > maxValue)
        return maxValue;
    return value;
}

}
