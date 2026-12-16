#pragma once

#include "RobotTypes.h"

namespace hexapod {

/**
 * A joint mapper that converts normalized policy actions into clamped, slew-limited radians and PCA9685 PWM ticks.
 *
 * @author Adi
 */
class JointMapper {

public:
    using ConfigArray = std::array<JointConfig, ACTION_DIM>;

    static constexpr float DEFAULT_MAX_RADIANS_PER_SECOND = 6.0f;
    static constexpr float UNLIMITED_STEP_RADIANS = 100.0f;
    static constexpr float MIN_ACTION = -1.0f;
    static constexpr float MAX_ACTION = 1.0f;
    static constexpr float ABSOLUTE_MIN_PULSE_MICROS = 500.0f;
    static constexpr float ABSOLUTE_MAX_PULSE_MICROS = 2500.0f;
    static constexpr float PCA9685_RESOLUTION_COUNTS = 4096.0f;
    static constexpr float SERVO_PWM_PERIOD_MICROS = 20000.0f;
    static constexpr long MIN_PWM_TICK = 0;
    static constexpr long MAX_PWM_TICK = 4095;

    static constexpr uint8_t BOARD_FRONT = 0;
    static constexpr uint8_t BOARD_MIDDLE = 1;
    static constexpr uint8_t BOARD_REAR = 2;
    static constexpr uint8_t RIGHT_LEG_CHANNEL_OFFSET = 0;
    static constexpr uint8_t LEFT_LEG_CHANNEL_OFFSET = 3;

    static constexpr float COXA_ACTION_SCALE = 0.55f;
    static constexpr float FEMUR_ACTION_SCALE = 0.75f;
    static constexpr float TIBIA_ACTION_SCALE = 0.80f;
    static constexpr float COXA_MIN_RADIANS = -0.60f;
    static constexpr float COXA_MAX_RADIANS = 0.60f;
    static constexpr float FEMUR_MIN_RADIANS = -0.85f;
    static constexpr float FEMUR_MAX_RADIANS = 0.85f;
    static constexpr float TIBIA_MIN_RADIANS = -0.85f;
    static constexpr float TIBIA_MAX_RADIANS = 1.25f;

    /**
     * Constructs a JointMapper with the specified per-joint configurations and slew rate limit.
     *
     * @param configs             per-joint mapping and calibration parameters
     * @param maxRadiansPerSecond maximum allowed joint angular velocity in radians per second
     */
    explicit JointMapper(const ConfigArray& configs = makeDefaultConfigs(),
                         float maxRadiansPerSecond = DEFAULT_MAX_RADIANS_PER_SECOND);

    /**
     * Creates the default eighteen-joint configuration matching simulation limits and board wiring.
     *
     * @return default configuration array for all joints
     */
    static ConfigArray makeDefaultConfigs();

    /**
     * Resets the slew-rate limiter state of this JointMapper to the specified joint angles.
     *
     * @param initialAngles joint angles in radians used as the starting reference
     */
    void reset(const JointAngles& initialAngles = JointAngles{});

    /**
     * Converts normalized policy actions to scaled, mechanically clamped, slew-limited radians using this JointMapper.
     *
     * @param action    normalized action vector in the range [-1, 1]
     * @param dtSeconds elapsed timestep in seconds for slew-rate limiting
     * @return target joint angles in radians
     */
    JointAngles actionToAngles(const ActionVector& action, float dtSeconds = CONTROL_DT_SECONDS);

    /**
     * Converts joint angles in radians into 12-bit PCA9685 PWM ticks using this JointMapper.
     *
     * @param angles target joint angles in radians
     * @return 12-bit PWM tick values for all eighteen joints
     */
    ServoTicks anglesToTicks(const JointAngles& angles) const;

    /**
     * Converts normalized policy actions directly into 12-bit PCA9685 PWM ticks using this JointMapper.
     *
     * @param action    normalized action vector in the range [-1, 1]
     * @param dtSeconds elapsed timestep in seconds for slew-rate limiting
     * @return 12-bit PWM tick values for all eighteen joints
     */
    ServoTicks actionToTicks(const ActionVector& action, float dtSeconds = CONTROL_DT_SECONDS);

    /**
     * Converts a servo pulse width in microseconds to a 12-bit PCA9685 tick count.
     *
     * @param pulseMicros desired pulse width in microseconds
     * @return clamped 12-bit PWM tick count
     */
    uint16_t pulseMicrosToTicks(float pulseMicros) const;

    /**
     * Returns a mutable reference to the configuration of a single joint on this JointMapper.
     *
     * @param index zero-based joint index in [0, 17]
     * @return mutable joint configuration reference
     */
    JointConfig& getJointConfig(int index) {
        return configs[index];
    }

    /**
     * Returns a read-only reference to the configuration of a single joint on this JointMapper.
     *
     * @param index zero-based joint index in [0, 17]
     * @return read-only joint configuration reference
     */
    const JointConfig& getJointConfig(int index) const {
        return configs[index];
    }

    /**
     * Returns the full array of joint configurations owned by this JointMapper.
     *
     * @return read-only reference to all eighteen joint configurations
     */
    const ConfigArray& getConfigs() const {
        return configs;
    }

private:
    ConfigArray configs;
    float maxRadiansPerSecond;
    JointAngles lastAngles{};

    /**
     * Clamps a scalar value to an inclusive range.
     *
     * @param value    input scalar
     * @param minValue lower inclusive bound
     * @param maxValue upper inclusive bound
     * @return clamped value
     */
    static float clampFloat(float value, float minValue, float maxValue);
};

}
