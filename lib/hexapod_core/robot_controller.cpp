#include "robot_controller.h"
#include <cmath>

namespace hexapod {

RobotController::RobotController(IImu& imu,
                                 IFootSensors& feet,
                                 IServoBus& servos,
                                 ICommandSource& cmd_src,
                                 PolicyRunner& policy,
                                 JointMapper& mapper,
                                 IVisionSource* vision,
                                 const ControllerConfig& cfg)
    : imu_(imu),
      feet_(feet),
      servos_(servos),
      cmd_src_(cmd_src),
      policy_(policy),
      mapper_(mapper),
      vision_(vision),
      cfg_(cfg) {}

float RobotController::clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

bool RobotController::init(uint32_t now_ms) {
    bool ok = true;
    ok &= imu_.init();
    ok &= feet_.init();
    ok &= servos_.init();
    ok &= cmd_src_.init();
    if (vision_ != nullptr) {
        vision_->init(); // Vision is optional; don't block boot if disconnected
    }

    policy_.reset();
    mapper_.reset(JointAngles{});
    fault_ = FaultCode::NONE;
    boot_start_ms_ = now_ms;

    if (!ok) {
        triggerEstop(FaultCode::IMU_TIMEOUT);
        return false;
    }

    mode_ = RobotMode::BOOT_SOFT_START;
    servos_.writeAll(mapper_.anglesToTicks(JointAngles{}));
    return true;
}

void RobotController::triggerEstop(FaultCode reason) {
    mode_ = RobotMode::E_STOP;
    fault_ = reason;
    active_cmd_ = VelocityCmd{};
    servos_.disableAll();
}

bool RobotController::clearEstop(uint32_t now_ms) {
    const ImuData imu = imu_.read(now_ms);
    if (!imu.valid) {
        return false;
    }
    if (std::fabs(imu.roll_rad) > cfg_.max_tilt_rad ||
        std::fabs(imu.pitch_rad) > cfg_.max_tilt_rad) {
        return false;
    }

    policy_.reset();
    mapper_.reset(JointAngles{});
    fault_ = FaultCode::NONE;
    boot_start_ms_ = now_ms;
    mode_ = RobotMode::BOOT_SOFT_START;
    return true;
}

void RobotController::update(uint32_t now_ms) {
    const ImuData imu = imu_.read(now_ms);
    if (imu.valid) {
        last_imu_ = imu;
    }
    last_touch_ = feet_.read(now_ms);

    const VelocityCmd incoming = cmd_src_.poll(now_ms);
    if (incoming.valid) {
        active_cmd_ = incoming;
    }

    if (mode_ == RobotMode::E_STOP) {
        servos_.disableAll();
        return;
    }

    if (active_cmd_.valid && active_cmd_.estop) {
        triggerEstop(FaultCode::USER_ESTOP);
        return;
    }

    if (!last_imu_.valid || (now_ms - last_imu_.timestamp_ms) > cfg_.imu_timeout_ms) {
        triggerEstop(FaultCode::IMU_TIMEOUT);
        return;
    }

    if (std::fabs(last_imu_.roll_rad) > cfg_.max_tilt_rad ||
        std::fabs(last_imu_.pitch_rad) > cfg_.max_tilt_rad) {
        triggerEstop(FaultCode::TILT_EXCEEDED);
        return;
    }

    VelocityCmd eff_cmd = active_cmd_;
    if (!eff_cmd.valid || (now_ms - eff_cmd.timestamp_ms) > cfg_.cmd_timeout_ms) {
        eff_cmd.vx = 0.0f;
        eff_cmd.vy = 0.0f;
        eff_cmd.yaw_rate = 0.0f;
    }

    if (vision_ != nullptr && eff_cmd.vx > 0.05f) {
        const VisionObstacle obs = vision_->poll(now_ms);
        if (obs.valid && (now_ms - obs.timestamp_ms) <= cfg_.vision_max_age && obs.mask != 0) {
            eff_cmd.yaw_rate = clampf(
                eff_cmd.yaw_rate + cfg_.vision_turn_weight * obs.turn_bias,
                -1.0f, 1.0f
            );
            if ((obs.mask & 0x02) != 0) {
                eff_cmd.vx *= 0.4f;
            }
        }
    }

    if (mode_ == RobotMode::BOOT_SOFT_START) {
        const float elapsed_s = static_cast<float>(now_ms - boot_start_ms_) / 1000.0f;
        if (elapsed_s < cfg_.soft_start_sec) {
            servos_.writeAll(mapper_.anglesToTicks(JointAngles{}));
            return;
        }
        mode_ = RobotMode::STAND_IDLE;
    }

    const float cmd_mag = std::sqrt(eff_cmd.vx * eff_cmd.vx +
                                    eff_cmd.vy * eff_cmd.vy +
                                    eff_cmd.yaw_rate * eff_cmd.yaw_rate);
    mode_ = (cmd_mag > 0.05f) ? RobotMode::WALK_POLICY : RobotMode::STAND_IDLE;

    const ActionVector raw_action = policy_.step(last_imu_, last_touch_, eff_cmd);
    const ServoTicks ticks = mapper_.actionToTicks(raw_action, kControlDt);
    servos_.writeAll(ticks);
}

}
