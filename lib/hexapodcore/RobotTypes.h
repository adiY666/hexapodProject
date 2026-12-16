#pragma once

#include <array>
#include <cstdint>

namespace hexapod {

constexpr int NUM_LEGS = 6;
constexpr int JOINTS_PER_LEG = 3;
constexpr int ACTION_DIM = NUM_LEGS * JOINTS_PER_LEG;
constexpr int OBSERVATION_DIM = 52;
constexpr int HIDDEN_DIM = 128;

constexpr float MATH_PI = 3.14159265358979323846f;
constexpr float MATH_TWO_PI = 2.0f * MATH_PI;
constexpr float MATH_HALF_PI = 0.5f * MATH_PI;
constexpr float CONTROL_DT_SECONDS = 0.04f;
constexpr float GAIT_FREQUENCY_HZ = 1.5f;
constexpr float MILLIS_PER_SECOND = 1000.0f;

constexpr float DEFAULT_JOINT_ACTION_SCALE = 0.55f;
constexpr float DEFAULT_JOINT_MIN_RADIANS = -0.60f;
constexpr float DEFAULT_JOINT_MAX_RADIANS = 0.60f;
constexpr float DEFAULT_JOINT_DIRECTION = 1.0f;
constexpr float DEFAULT_JOINT_ZERO_MICROS = 1500.0f;
constexpr float DEFAULT_JOINT_MICROS_PER_RADIAN = 636.62f;
constexpr float DEFAULT_JOINT_MIN_MICROS = 550.0f;
constexpr float DEFAULT_JOINT_MAX_MICROS = 2450.0f;

constexpr uint8_t OBSTACLE_MASK_NONE = 0x00;
constexpr uint8_t OBSTACLE_MASK_LEFT = 0x01;
constexpr uint8_t OBSTACLE_MASK_CENTER = 0x02;
constexpr uint8_t OBSTACLE_MASK_RIGHT = 0x04;

/**
 * A leg index ordering matching the simulation leg specification.
 *
 * @author Adi
 */
enum LegIndex : uint8_t {
    LEG_RF = 0,
    LEG_RM = 1,
    LEG_RR = 2,
    LEG_LF = 3,
    LEG_LM = 4,
    LEG_LR = 5
};

/**
 * A high-level operating mode of the hexapod controller.
 *
 * @author Adi
 */
enum class RobotMode : uint8_t {
    BOOT_SOFT_START = 0,
    STAND_IDLE = 1,
    WALK_POLICY = 2,
    CALIBRATION = 3,
    E_STOP = 4
};

/**
 * A safety fault reason latched when the controller enters emergency stop.
 *
 * @author Adi
 */
enum class FaultCode : uint8_t {
    NONE = 0,
    TILT_EXCEEDED = 1,
    IMU_TIMEOUT = 2,
    RADIO_TIMEOUT = 3,
    USER_ESTOP = 4
};

using ObservationVector = std::array<float, OBSERVATION_DIM>;
using ActionVector = std::array<float, ACTION_DIM>;
using JointAngles = std::array<float, ACTION_DIM>;
using ServoTicks = std::array<uint16_t, ACTION_DIM>;
using FootTouch = std::array<float, NUM_LEGS>;

/**
 * An inertial measurement sample containing orientation and angular rates.
 *
 * @author Adi
 */
struct IMUData {

    float rollRadians = 0.0f;
    float pitchRadians = 0.0f;
    float gyroX = 0.0f;
    float gyroY = 0.0f;
    float gyroZ = 0.0f;
    bool valid = false;
    uint32_t timestampMillis = 0;
};

/**
 * A chassis velocity command with emergency stop status and timestamp.
 *
 * @author Adi
 */
struct VelocityCommand {

    float velocityX = 0.0f;
    float velocityY = 0.0f;
    float yawRate = 0.0f;
    bool estop = false;
    bool valid = false;
    uint32_t timestampMillis = 0;
};

/**
 * An obstacle detection sample produced by the vision coprocessor.
 *
 * @author Adi
 */
struct VisionObstacle {

    uint8_t mask = OBSTACLE_MASK_NONE;
    float turnBias = 0.0f;
    bool valid = false;
    uint32_t timestampMillis = 0;
};

/**
 * A joint configuration storing hardware mapping, mechanical limits, and calibration values.
 *
 * @author Adi
 */
struct JointConfig {

    uint8_t boardIndex = 0;
    uint8_t channel = 0;
    float actionScale = DEFAULT_JOINT_ACTION_SCALE;
    float minRadians = DEFAULT_JOINT_MIN_RADIANS;
    float maxRadians = DEFAULT_JOINT_MAX_RADIANS;
    float direction = DEFAULT_JOINT_DIRECTION;
    float zeroMicros = DEFAULT_JOINT_ZERO_MICROS;
    float microsPerRadian = DEFAULT_JOINT_MICROS_PER_RADIAN;
    float minMicros = DEFAULT_JOINT_MIN_MICROS;
    float maxMicros = DEFAULT_JOINT_MAX_MICROS;
};

}
