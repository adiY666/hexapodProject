#include <cmath>
#include <unity.h>
#include <vector>
#include "PolicyRunner.h"

using namespace hexapod;

namespace {

constexpr float ZERO_TOLERANCE = 1e-6f;
constexpr float FLOAT_TOLERANCE = 1e-5f;
constexpr float TEST_BIAS_VALUE = 0.5f;
constexpr float TEST_WALK_VELOCITY_X = 0.4f;
constexpr float MIN_ACTIVE_CLOCK_SIN = 0.1f;
constexpr float TEST_YAW_HOLD_KP = 1.5f;
constexpr float TEST_DRIFT_GYRO_Z = 0.5f;
constexpr float EXPECTED_YAW_CORRECTION = -0.03f;
constexpr float CONTACT_ON = 1.0f;
constexpr float CONTACT_OFF = 0.0f;
constexpr float DEFAULT_STANDARD_DEVIATION = 1.0f;
constexpr int TEST_JOINT_INDEX = 0;

/**
 * A zero-initialized policy weight container used for deterministic unit tests.
 *
 * @author Adi
 */
struct ZeroWeights {

    std::vector<float> observationMean = std::vector<float>(OBSERVATION_DIM, 0.0f);
    std::vector<float> observationStd = std::vector<float>(OBSERVATION_DIM, DEFAULT_STANDARD_DEVIATION);
    std::vector<float> layer0Weights = std::vector<float>(HIDDEN_DIM * OBSERVATION_DIM, 0.0f);
    std::vector<float> layer0Biases = std::vector<float>(HIDDEN_DIM, 0.0f);
    std::vector<float> layer1Weights = std::vector<float>(HIDDEN_DIM * HIDDEN_DIM, 0.0f);
    std::vector<float> layer1Biases = std::vector<float>(HIDDEN_DIM, 0.0f);
    std::vector<float> layer2Weights = std::vector<float>(ACTION_DIM * HIDDEN_DIM, 0.0f);
    std::vector<float> layer2Biases = std::vector<float>(ACTION_DIM, 0.0f);

    /**
     * Returns a PolicyWeightsView referencing the backing buffers of this ZeroWeights.
     *
     * @return non-owning policy weight view
     */
    PolicyWeightsView getView() const {
        return {
            observationMean.data(),
            observationStd.data(),
            layer0Weights.data(),
            layer0Biases.data(),
            layer1Weights.data(),
            layer1Biases.data(),
            layer2Weights.data(),
            layer2Biases.data()
        };
    }
};

}

/**
 * Unity hook executed before each unit test case.
 */
void setUp(void) {
}

/**
 * Unity hook executed after each unit test case.
 */
void tearDown(void) {
}

/**
 * Verifies that the gait clock sin and cos observations remain zero while standing still.
 */
void testClockZeroWhileStanding() {
    ZeroWeights weights;
    PolicyRunner runner(weights.getView());

    IMUData imu{};
    FootTouch touch = {CONTACT_ON, CONTACT_ON, CONTACT_ON, CONTACT_ON, CONTACT_ON, CONTACT_ON};
    VelocityCommand standCommand{};

    runner.step(imu, touch, standCommand);
    TEST_ASSERT_FLOAT_WITHIN(
        ZERO_TOLERANCE,
        0.0f,
        runner.getLastObservation()[PolicyRunner::OBSERVATION_CLOCK_SIN_INDEX]
    );
    TEST_ASSERT_FLOAT_WITHIN(
        ZERO_TOLERANCE,
        0.0f,
        runner.getLastObservation()[PolicyRunner::OBSERVATION_CLOCK_COS_INDEX]
    );
}

/**
 * Verifies that the gait clock advances during walking and previous actions shift into history slots.
 */
void testClockAndActionHistoryAdvance() {
    ZeroWeights weights;
    weights.layer2Biases[TEST_JOINT_INDEX] = TEST_BIAS_VALUE;
    PolicyRunner runner(weights.getView());

    IMUData imu{};
    FootTouch touch = {CONTACT_ON, CONTACT_OFF, CONTACT_ON, CONTACT_OFF, CONTACT_ON, CONTACT_OFF};
    VelocityCommand walkCommand{};
    walkCommand.velocityX = TEST_WALK_VELOCITY_X;

    const ActionVector firstAction = runner.step(imu, touch, walkCommand);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, std::tanh(TEST_BIAS_VALUE), firstAction[TEST_JOINT_INDEX]);
    TEST_ASSERT_TRUE(
        std::fabs(runner.getLastObservation()[PolicyRunner::OBSERVATION_CLOCK_SIN_INDEX]) > MIN_ACTIVE_CLOCK_SIN
    );

    runner.step(imu, touch, walkCommand);
    TEST_ASSERT_FLOAT_WITHIN(
        FLOAT_TOLERANCE,
        firstAction[TEST_JOINT_INDEX],
        runner.getLastObservation()[PolicyRunner::OBSERVATION_PREVIOUS_ACTION_START_INDEX + TEST_JOINT_INDEX]
    );
    TEST_ASSERT_FLOAT_WITHIN(
        FLOAT_TOLERANCE,
        0.0f,
        runner.getLastObservation()[PolicyRunner::OBSERVATION_PREVIOUS2_ACTION_START_INDEX + TEST_JOINT_INDEX]
    );
}

/**
 * Verifies that proportional yaw-hold feedback opposes gyro drift during straight walking.
 */
void testYawHoldCorrectsDrift() {
    ZeroWeights weights;
    PolicyRunner runner(weights.getView());
    runner.setYawHoldGain(TEST_YAW_HOLD_KP);

    IMUData imu{};
    imu.gyroZ = TEST_DRIFT_GYRO_Z;
    FootTouch touch = {CONTACT_ON, CONTACT_ON, CONTACT_ON, CONTACT_ON, CONTACT_ON, CONTACT_ON};
    VelocityCommand straightCommand{};
    straightCommand.velocityX = TEST_WALK_VELOCITY_X;

    runner.step(imu, touch, straightCommand);
    TEST_ASSERT_FLOAT_WITHIN(
        FLOAT_TOLERANCE,
        EXPECTED_YAW_CORRECTION,
        runner.getLastObservation()[PolicyRunner::OBSERVATION_COMMAND_YAW_RATE_INDEX]
    );
}

/**
 * Runs all PolicyRunner native unit tests.
 *
 * @return Unity test suite exit code
 */
int main() {
    UNITY_BEGIN();
    RUN_TEST(testClockZeroWhileStanding);
    RUN_TEST(testClockAndActionHistoryAdvance);
    RUN_TEST(testYawHoldCorrectsDrift);
    return UNITY_END();
}
