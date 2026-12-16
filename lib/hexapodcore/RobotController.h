#pragma once

#include "HALInterfaces.h"
#include "JointMapper.h"
#include "PolicyRunner.h"
#include "RobotTypes.h"

namespace hexapod {

/**
 * A configuration container storing watchdog timeouts and blending weights for a RobotController.
 *
 * @author Adi
 */
struct ControllerConfig {

    static constexpr float DEFAULT_SOFT_START_SECONDS = 2.0f;
    static constexpr float DEFAULT_MAX_TILT_RADIANS = 0.87f;
    static constexpr uint32_t DEFAULT_IMU_TIMEOUT_MILLIS = 120;
    static constexpr uint32_t DEFAULT_COMMAND_TIMEOUT_MILLIS = 500;
    static constexpr uint32_t DEFAULT_VISION_MAX_AGE_MILLIS = 250;
    static constexpr float DEFAULT_VISION_TURN_WEIGHT = 0.6f;

    float softStartSeconds = DEFAULT_SOFT_START_SECONDS;
    float maxTiltRadians = DEFAULT_MAX_TILT_RADIANS;
    uint32_t imuTimeoutMillis = DEFAULT_IMU_TIMEOUT_MILLIS;
    uint32_t commandTimeoutMillis = DEFAULT_COMMAND_TIMEOUT_MILLIS;
    uint32_t visionMaxAgeMillis = DEFAULT_VISION_MAX_AGE_MILLIS;
    float visionTurnWeight = DEFAULT_VISION_TURN_WEIGHT;
};

/**
 * A supervisory controller managing the hexapod state machine, safety watchdogs, and 25 Hz policy loop.
 *
 * @author Adi
 */
class RobotController {

public:
    static constexpr float FORWARD_VISION_MIN_VELOCITY_X = 0.05f;
    static constexpr float MOVING_COMMAND_THRESHOLD = 0.05f;
    static constexpr float MIN_YAW_RATE = -1.0f;
    static constexpr float MAX_YAW_RATE = 1.0f;
    static constexpr float CENTER_OBSTACLE_SPEED_SCALE = 0.4f;

    /**
     * Constructs a RobotController bound to the provided hardware interfaces and algorithm modules.
     *
     * @param imu           inertial measurement unit interface
     * @param feet          foot contact sensor interface
     * @param servos        servo bus interface
     * @param commandSource remote velocity command source
     * @param policy        neural network policy runner
     * @param mapper        joint angle to PWM tick mapper
     * @param vision        optional vision obstacle source, or nullptr if unused
     * @param config        watchdog and blending configuration
     */
    RobotController(IIMU& imu,
                    IFootSensors& feet,
                    IServoBus& servos,
                    ICommandSource& commandSource,
                    PolicyRunner& policy,
                    JointMapper& mapper,
                    IVisionSource* vision = nullptr,
                    const ControllerConfig& config = ControllerConfig{});

    /**
     * Initializes hardware peripherals and transitions this RobotController into soft-start mode.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return true if all required hardware peripherals initialized successfully
     */
    bool init(uint32_t nowMillis);

    /**
     * Executes one deterministic 25 Hz control cycle on this RobotController.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     */
    void update(uint32_t nowMillis);

    /**
     * Latches emergency stop on this RobotController and immediately disables all servo outputs.
     *
     * @param reason fault code identifying why emergency stop was triggered
     */
    void triggerESTOP(FaultCode reason);

    /**
     * Clears emergency stop on this RobotController if the IMU is healthy and body tilt is safe.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return true if emergency stop was cleared and soft-start began
     */
    bool clearESTOP(uint32_t nowMillis);

    /**
     * Returns the current operating mode of this RobotController.
     *
     * @return active robot mode
     */
    RobotMode getMode() const {
        return mode;
    }

    /**
     * Returns the currently latched fault code of this RobotController.
     *
     * @return active fault code
     */
    FaultCode getFault() const {
        return fault;
    }

    /**
     * Returns the most recent valid IMU sample recorded by this RobotController.
     *
     * @return last valid IMU data
     */
    const IMUData& getLastIMU() const {
        return lastIMU;
    }

    /**
     * Returns the most recent foot contact states recorded by this RobotController.
     *
     * @return last read foot touch array
     */
    const FootTouch& getLastTouch() const {
        return lastTouch;
    }

    /**
     * Returns the latest valid velocity command received by this RobotController.
     *
     * @return active velocity command
     */
    const VelocityCommand& getActiveCommand() const {
        return activeCommand;
    }

private:
    IIMU& imu;
    IFootSensors& feet;
    IServoBus& servos;
    ICommandSource& commandSource;
    PolicyRunner& policy;
    JointMapper& mapper;
    IVisionSource* vision;
    ControllerConfig config;

    RobotMode mode = RobotMode::BOOT_SOFT_START;
    FaultCode fault = FaultCode::NONE;
    uint32_t bootStartMillis = 0;

    IMUData lastIMU{};
    FootTouch lastTouch{};
    VelocityCommand activeCommand{};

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
