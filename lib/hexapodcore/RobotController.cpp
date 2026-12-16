#include "RobotController.h"

#include <cmath>

namespace hexapod {

RobotController::RobotController(IIMU& imu,
                                 IFootSensors& feet,
                                 IServoBus& servos,
                                 ICommandSource& commandSource,
                                 PolicyRunner& policy,
                                 JointMapper& mapper,
                                 IVisionSource* vision,
                                 const ControllerConfig& config)
    : imu(imu),
      feet(feet),
      servos(servos),
      commandSource(commandSource),
      policy(policy),
      mapper(mapper),
      vision(vision),
      config(config) {
}

bool RobotController::init(uint32_t nowMillis) {
    bool initialized = true;
    initialized &= imu.init();
    initialized &= feet.init();
    initialized &= servos.init();
    initialized &= commandSource.init();
    if (vision != nullptr)
        vision->init();

    policy.reset();
    mapper.reset(JointAngles{});
    fault = FaultCode::NONE;
    bootStartMillis = nowMillis;

    if (!initialized) {
        triggerESTOP(FaultCode::IMU_TIMEOUT);
        return false;
    }

    mode = RobotMode::BOOT_SOFT_START;
    servos.writeAll(mapper.anglesToTicks(JointAngles{}));
    return true;
}

void RobotController::update(uint32_t nowMillis) {
    const IMUData imuSample = imu.read(nowMillis);
    if (imuSample.valid)
        lastIMU = imuSample;
    lastTouch = feet.read(nowMillis);

    const VelocityCommand incomingCommand = commandSource.poll(nowMillis);
    if (incomingCommand.valid)
        activeCommand = incomingCommand;

    if (mode == RobotMode::E_STOP) {
        servos.disableAll();
        return;
    }

    if (activeCommand.valid && activeCommand.estop) {
        triggerESTOP(FaultCode::USER_ESTOP);
        return;
    }

    if (!lastIMU.valid || (nowMillis - lastIMU.timestampMillis) > config.imuTimeoutMillis) {
        triggerESTOP(FaultCode::IMU_TIMEOUT);
        return;
    }

    if (std::fabs(lastIMU.rollRadians) > config.maxTiltRadians ||
        std::fabs(lastIMU.pitchRadians) > config.maxTiltRadians) {
        triggerESTOP(FaultCode::TILT_EXCEEDED);
        return;
    }

    VelocityCommand effectiveCommand = activeCommand;
    if (!effectiveCommand.valid || (nowMillis - effectiveCommand.timestampMillis) > config.commandTimeoutMillis) {
        effectiveCommand.velocityX = 0.0f;
        effectiveCommand.velocityY = 0.0f;
        effectiveCommand.yawRate = 0.0f;
    }

    if (vision != nullptr && effectiveCommand.velocityX > FORWARD_VISION_MIN_VELOCITY_X) {
        const VisionObstacle obstacle = vision->poll(nowMillis);
        const bool isFresh = obstacle.valid && (nowMillis - obstacle.timestampMillis) <= config.visionMaxAgeMillis;
        if (isFresh && obstacle.mask != OBSTACLE_MASK_NONE) {
            effectiveCommand.yawRate = clampFloat(
                effectiveCommand.yawRate + config.visionTurnWeight * obstacle.turnBias,
                MIN_YAW_RATE,
                MAX_YAW_RATE
            );
            if ((obstacle.mask & OBSTACLE_MASK_CENTER) != 0)
                effectiveCommand.velocityX *= CENTER_OBSTACLE_SPEED_SCALE;
        }
    }

    if (mode == RobotMode::BOOT_SOFT_START) {
        const float elapsedSeconds = static_cast<float>(nowMillis - bootStartMillis) / MILLIS_PER_SECOND;
        if (elapsedSeconds < config.softStartSeconds) {
            servos.writeAll(mapper.anglesToTicks(JointAngles{}));
            return;
        }
        mode = RobotMode::STAND_IDLE;
    }

    const float commandMagnitude = std::sqrt(effectiveCommand.velocityX * effectiveCommand.velocityX +
                                             effectiveCommand.velocityY * effectiveCommand.velocityY +
                                             effectiveCommand.yawRate * effectiveCommand.yawRate);
    mode = (commandMagnitude > MOVING_COMMAND_THRESHOLD) ? RobotMode::WALK_POLICY : RobotMode::STAND_IDLE;

    const ActionVector rawAction = policy.step(lastIMU, lastTouch, effectiveCommand);
    const ServoTicks ticks = mapper.actionToTicks(rawAction, CONTROL_DT_SECONDS);
    servos.writeAll(ticks);
}

float RobotController::clampFloat(float value, float minValue, float maxValue) {
    if (value < minValue)
        return minValue;
    if (value > maxValue)
        return maxValue;
    return value;
}

void RobotController::triggerESTOP(FaultCode reason) {
    mode = RobotMode::E_STOP;
    fault = reason;
    activeCommand = VelocityCommand{};
    servos.disableAll();
}

bool RobotController::clearESTOP(uint32_t nowMillis) {
    const IMUData imuSample = imu.read(nowMillis);
    if (!imuSample.valid)
        return false;
    if (std::fabs(imuSample.rollRadians) > config.maxTiltRadians ||
        std::fabs(imuSample.pitchRadians) > config.maxTiltRadians) {
        return false;
    }

    policy.reset();
    mapper.reset(JointAngles{});
    fault = FaultCode::NONE;
    bootStartMillis = nowMillis;
    mode = RobotMode::BOOT_SOFT_START;
    return true;
}

}
