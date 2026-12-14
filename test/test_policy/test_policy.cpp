#include <unity.h>
#include <cmath>
#include <vector>
#include "policy_runner.h"

using namespace hexapod;

void setUp(void) {}
void tearDown(void) {}

struct ZeroWeights {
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

void test_clock_zero_while_standing() {
    ZeroWeights zw;
    PolicyRunner runner(zw.view());

    ImuData imu{};
    FootTouch touch = {1, 1, 1, 1, 1, 1};
    VelocityCmd stand_cmd{};

    runner.step(imu, touch, stand_cmd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, runner.lastObs()[50]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, runner.lastObs()[51]);
}

void test_clock_and_action_history_advance() {
    ZeroWeights zw;
    zw.b2[0] = 0.5f; // tanh(0.5) ~= 0.462117
    PolicyRunner runner(zw.view());

    ImuData imu{};
    FootTouch touch = {1, 0, 1, 0, 1, 0};
    VelocityCmd walk_cmd{};
    walk_cmd.vx = 0.4f;

    ActionVector a1 = runner.step(imu, touch, walk_cmd);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, std::tanh(0.5f), a1[0]);
    TEST_ASSERT_TRUE(std::fabs(runner.lastObs()[50]) > 0.1f); // sin(phase) active

    // Second step should carry a1 into prev_action slot [11]
    runner.step(imu, touch, walk_cmd);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, a1[0], runner.lastObs()[11]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f,  runner.lastObs()[29]); // prev2 was 0
}

void test_yaw_hold_corrects_drift() {
    ZeroWeights zw;
    PolicyRunner runner(zw.view());
    runner.setYawHoldGain(1.5f);

    ImuData imu{};
    imu.gyro_z = 0.5f; // Drifting left at 0.5 rad/s
    FootTouch touch = {1, 1, 1, 1, 1, 1};
    VelocityCmd straight{};
    straight.vx = 0.4f;

    runner.step(imu, touch, straight);
    // yaw_err = 0.5 * 0.04 = 0.02 -> correction = -1.5 * 0.02 = -0.03 rad/s
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.03f, runner.lastObs()[49]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_clock_zero_while_standing);
    RUN_TEST(test_clock_and_action_history_advance);
    RUN_TEST(test_yaw_hold_corrects_drift);
    return UNITY_END();
}
