#include <unity.h>
#include <vector>
#include "../mocks/mock_hardware.h"
#include "robot_controller.h"

using namespace hexapod;

void setUp(void) {}
void tearDown(void) {}

struct DummyWeights {
    std::vector<float> obs_mean = std::vector<float>(kObsDim, 0.0f);
    std::vector<float> obs_std  = std::vector<float>(kObsDim, 1.0f);
    std::vector<float> w0       = std::vector<float>(kHiddenDim * kObsDim, 0.0f);
    std::vector<float> b0       = std::vector<float>(kHiddenDim, 0.0f);
    std::vector<float> w1       = std::vector<float>(kHiddenDim * kHiddenDim, 0.0f);
    std::vector<float> b1       = std::vector<float>(kHiddenDim, 0.0f);
    std::vector<float> w2       = std::vector<float>(kActDim * kHiddenDim, 0.0f);
    std::vector<float> b2       = std::vector<float>(kActDim, 0.0f);

    PolicyWeightsView view() const {
        return {obs_mean.data(), obs_std.data(), w0.data(), b0.data(),
                w1.data(), b1.data(), w2.data(), b2.data()};
    }
};

void test_soft_start_then_walk() {
    DummyWeights dw;
    PolicyRunner policy(dw.view());
    JointMapper mapper;
    MockImu imu;
    MockFootSensors feet;
    MockServoBus servos;
    MockCommandSource cmd;

    ControllerConfig cfg{};
    cfg.soft_start_sec = 1.0f;

    RobotController ctrl(imu, feet, servos, cmd, policy, mapper, nullptr, cfg);
    TEST_ASSERT_TRUE(ctrl.init(0));
    TEST_ASSERT_EQUAL(RobotMode::BOOT_SOFT_START, ctrl.mode());

    imu.next_data = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true, 500};
    cmd.next_cmd  = {0.4f, 0.0f, 0.0f, false, true, 500};

    // At 500 ms (< 1.0s), still holding neutral in BOOT_SOFT_START
    ctrl.update(500);
    TEST_ASSERT_EQUAL(RobotMode::BOOT_SOFT_START, ctrl.mode());

    // At 1040 ms (>= 1.0s), transitions to WALK_POLICY
    imu.next_data.timestamp_ms = 1040;
    cmd.next_cmd.timestamp_ms  = 1040;
    ctrl.update(1040);
    TEST_ASSERT_EQUAL(RobotMode::WALK_POLICY, ctrl.mode());
}

void test_radio_timeout_falls_back_to_stand() {
    DummyWeights dw;
    PolicyRunner policy(dw.view());
    JointMapper mapper;
    MockImu imu;
    MockFootSensors feet;
    MockServoBus servos;
    MockCommandSource cmd;

    ControllerConfig cfg{};
    cfg.soft_start_sec = 0.0f;
    cfg.cmd_timeout_ms = 500;

    RobotController ctrl(imu, feet, servos, cmd, policy, mapper, nullptr, cfg);
    ctrl.init(0);

    imu.next_data = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true, 100};
    cmd.next_cmd  = {0.4f, 0.0f, 0.0f, false, true, 100};
    ctrl.update(100);
    TEST_ASSERT_EQUAL(RobotMode::WALK_POLICY, ctrl.mode());

    // Simulate no new radio packets for > 500 ms (IMU stays fresh)
    cmd.next_cmd.valid = false;
    imu.next_data.timestamp_ms = 700;
    ctrl.update(700);
    TEST_ASSERT_EQUAL(RobotMode::STAND_IDLE, ctrl.mode());
    TEST_ASSERT_TRUE(servos.enabled); // Servos stay powered in stand, not dropped
}

void test_excessive_tilt_triggers_estop_and_cuts_pwm() {
    DummyWeights dw;
    PolicyRunner policy(dw.view());
    JointMapper mapper;
    MockImu imu;
    MockFootSensors feet;
    MockServoBus servos;
    MockCommandSource cmd;

    ControllerConfig cfg{};
    cfg.soft_start_sec = 0.0f;

    RobotController ctrl(imu, feet, servos, cmd, policy, mapper, nullptr, cfg);
    ctrl.init(0);

    // Flip robot to 65 degrees (~1.13 rad)
    imu.next_data = {1.13f, 0.0f, 0.0f, 0.0f, 0.0f, true, 40};
    ctrl.update(40);

    TEST_ASSERT_EQUAL(RobotMode::E_STOP, ctrl.mode());
    TEST_ASSERT_EQUAL(FaultCode::TILT_EXCEEDED, ctrl.fault());
    TEST_ASSERT_FALSE(servos.enabled);

    // Cannot clear E-STOP while still tilted
    TEST_ASSERT_FALSE(ctrl.clearEstop(80));

    // Once upright again, clearEstop succeeds and enters soft-start
    imu.next_data = {0.02f, -0.01f, 0.0f, 0.0f, 0.0f, true, 120};
    TEST_ASSERT_TRUE(ctrl.clearEstop(120));
    TEST_ASSERT_EQUAL(RobotMode::BOOT_SOFT_START, ctrl.mode());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_soft_start_then_walk);
    RUN_TEST(test_radio_timeout_falls_back_to_stand);
    RUN_TEST(test_excessive_tilt_triggers_estop_and_cuts_pwm);
    return UNITY_END();
}
