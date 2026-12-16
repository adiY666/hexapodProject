#pragma once
#include "hal_interfaces.h"
#include "joint_mapper.h"
#include "policy_runner.h"
#include "robot_types.h"

namespace hexapod {

struct ControllerConfig {
    float soft_start_sec     = 2.0f;  // Ramp servos smoothly to neutral on boot
    float max_tilt_rad       = 0.87f; // ~50 deg -> trigger E-STOP
    uint32_t imu_timeout_ms  = 120;   // 3 missed 25Hz frames -> IMU fault
    uint32_t cmd_timeout_ms  = 500;   // Radio dropout -> zero velocity (soft fallback)
    uint32_t vision_max_age  = 250;   // Ignore stale XIAO packets
    float vision_turn_weight = 0.6f;  // Blend factor for obstacle avoidance
};

class RobotController {
public:
    RobotController(IImu& imu,
                    IFootSensors& feet,
                    IServoBus& servos,
                    ICommandSource& cmd_src,
                    PolicyRunner& policy,
                    JointMapper& mapper,
                    IVisionSource* vision = nullptr,
                    const ControllerConfig& cfg = ControllerConfig{});

    // Initializes hardware interfaces and resets state to BOOT_SOFT_START.
    bool init(uint32_t now_ms);

    // Executes one deterministic 25 Hz (40 ms) control tick.
    void update(uint32_t now_ms);

    // Latches E-STOP immediately and cuts servo PWM output.
    void triggerEstop(FaultCode reason);

    // Clears E-STOP only if IMU is healthy and robot is upright.
    bool clearEstop(uint32_t now_ms);

    RobotMode mode() const { return mode_; }
    FaultCode fault() const { return fault_; }
    const ImuData& lastImu() const { return last_imu_; }
    const FootTouch& lastTouch() const { return last_touch_; }
    const VelocityCmd& activeCmd() const { return active_cmd_; }

private:
    static float clampf(float x, float lo, float hi);

    IImu& imu_;
    IFootSensors& feet_;
    IServoBus& servos_;
    ICommandSource& cmd_src_;
    PolicyRunner& policy_;
    JointMapper& mapper_;
    IVisionSource* vision_;
    ControllerConfig cfg_;

    RobotMode mode_        = RobotMode::BOOT_SOFT_START;
    FaultCode fault_       = FaultCode::NONE;
    uint32_t boot_start_ms_ = 0;

    ImuData last_imu_{};
    FootTouch last_touch_{};
    VelocityCmd active_cmd_{};
};

}
