#include <unity.h>
#include <vector>
#include "../mocks/MockHardware.h"
#include "RobotController.h"

using namespace hexapod;

namespace {

constexpr float DEFAULT_STANDARD_DEVIATION = 1.0f;
constexpr float ONE_SECOND_SOFT_START = 1.0f;
constexpr float ZERO_SOFT_START = 0.0f;
constexpr float TEST_WALK_VELOCITY_X = 0.4f;
constexpr float EXCESSIVE_ROLL_RADIANS = 1.13f;
constexpr float LEVEL_ROLL_RADIANS = 0.02f;
constexpr float LEVEL_PITCH_RADIANS = -0.01f;

constexpr uint32_t TIME_BOOT_MILLIS = 0;
constexpr uint32_t TIME_TICK1_MILLIS = 40;
constexpr uint32_t TIME_TICK2_MILLIS = 80;
constexpr uint32_t TIME_WALK_START_MILLIS = 100;
constexpr uint32_t TIME_RECOVERY_MILLIS = 120;
constexpr uint32_t TIME_MID_SOFT_START_MILLIS = 500;
constexpr uint32_t TIME_AFTER_TIMEOUT_MILLIS = 700;
constexpr uint32_t TIME_AFTER_SOFT_START_MILLIS = 1040;
constexpr uint32_t TEST_COMMAND_TIMEOUT_MILLIS = 500;

/**
 * A zero-initialized policy weight container used for controller state-machine tests.
 *
 * @author Adi
 */
struct DummyWeights {

    std::vector<float> observationMean = std::vector<float>(OBSERVATION_DIM, 0.0f);
    std::vector<float> observationStd = std::vector<float>(OBSERVATION_DIM, DEFAULT_STANDARD_DEVIATION);
    std::vector<float> layer0Weights = std::vector<float>(HIDDEN_DIM * OBSERVATION_DIM, 0.0f);
    std::vector<float> layer0Biases = std::vector<float>(HIDDEN_DIM, 0.0f);
    std::vector<float> layer1Weights = std::vector<float>(HIDDEN_DIM * HIDDEN_DIM, 0.0f);
    std::vector<float> layer1Biases = std::vector<float>(HIDDEN_DIM, 0.0f);
    std::vector<float> layer2Weights = std::vector<float>(ACTION_DIM * HIDDEN_DIM, 0.0f);
    std::vector<float> layer2Biases = std::vector<float>(ACTION_DIM, 0.0f);

    /**
     * Returns a PolicyWeightsView referencing the backing buffers of this DummyWeights.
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
 * Verifies that RobotController holds neutral during soft-start and then enters walking mode.
 */
void testSoftStartThenWalk() {
    DummyWeights weights;
    PolicyRunner policy(weights.getView());
    JointMapper mapper;
    MockIMU imu;
    MockFootSensors feet;
    MockServoBus servos;
    MockCommandSource commandSource;

    ControllerConfig config{};
    config.softStartSeconds = ONE_SECOND_SOFT_START;

    RobotController controller(imu, feet, servos, commandSource, policy, mapper, nullptr, config);
    TEST_ASSERT_TRUE(controller.init(TIME_BOOT_MILLIS));
    TEST_ASSERT_EQUAL(RobotMode::BOOT_SOFT_START, controller.getMode());

    imu.nextData = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true, TIME_MID_SOFT_START_MILLIS};
    commandSource.nextCommand = {TEST_WALK_VELOCITY_X, 0.0f, 0.0f, false, true, TIME_MID_SOFT_START_MILLIS};

    controller.update(TIME_MID_SOFT_START_MILLIS);
    TEST_ASSERT_EQUAL(RobotMode::BOOT_SOFT_START, controller.getMode());

    imu.nextData.timestampMillis = TIME_AFTER_SOFT_START_MILLIS;
    commandSource.nextCommand.timestampMillis = TIME_AFTER_SOFT_START_MILLIS;
    controller.update(TIME_AFTER_SOFT_START_MILLIS);
    TEST_ASSERT_EQUAL(RobotMode::WALK_POLICY, controller.getMode());
}

/**
 * Verifies that a stale radio command falls back cleanly to standing idle without cutting servo power.
 */
void testRadioTimeoutFallsBackToStand() {
    DummyWeights weights;
    PolicyRunner policy(weights.getView());
    JointMapper mapper;
    MockIMU imu;
    MockFootSensors feet;
    MockServoBus servos;
    MockCommandSource commandSource;

    ControllerConfig config{};
    config.softStartSeconds = ZERO_SOFT_START;
    config.commandTimeoutMillis = TEST_COMMAND_TIMEOUT_MILLIS;

    RobotController controller(imu, feet, servos, commandSource, policy, mapper, nullptr, config);
    controller.init(TIME_BOOT_MILLIS);

    imu.nextData = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true, TIME_WALK_START_MILLIS};
    commandSource.nextCommand = {TEST_WALK_VELOCITY_X, 0.0f, 0.0f, false, true, TIME_WALK_START_MILLIS};
    controller.update(TIME_WALK_START_MILLIS);
    TEST_ASSERT_EQUAL(RobotMode::WALK_POLICY, controller.getMode());

    commandSource.nextCommand.valid = false;
    imu.nextData.timestampMillis = TIME_AFTER_TIMEOUT_MILLIS;
    controller.update(TIME_AFTER_TIMEOUT_MILLIS);
    TEST_ASSERT_EQUAL(RobotMode::STAND_IDLE, controller.getMode());
    TEST_ASSERT_TRUE(servos.enabled);
}

/**
 * Verifies that exceeding body tilt latches E-STOP, disables PWM, and only clears once upright.
 */
void testExcessiveTiltTriggersESTOPAndCutsPWM() {
    DummyWeights weights;
    PolicyRunner policy(weights.getView());
    JointMapper mapper;
    MockIMU imu;
    MockFootSensors feet;
    MockServoBus servos;
    MockCommandSource commandSource;

    ControllerConfig config{};
    config.softStartSeconds = ZERO_SOFT_START;

    RobotController controller(imu, feet, servos, commandSource, policy, mapper, nullptr, config);
    controller.init(TIME_BOOT_MILLIS);

    imu.nextData = {EXCESSIVE_ROLL_RADIANS, 0.0f, 0.0f, 0.0f, 0.0f, true, TIME_TICK1_MILLIS};
    controller.update(TIME_TICK1_MILLIS);

    TEST_ASSERT_EQUAL(RobotMode::E_STOP, controller.getMode());
    TEST_ASSERT_EQUAL(FaultCode::TILT_EXCEEDED, controller.getFault());
    TEST_ASSERT_FALSE(servos.enabled);

    TEST_ASSERT_FALSE(controller.clearESTOP(TIME_TICK2_MILLIS));

    imu.nextData = {LEVEL_ROLL_RADIANS, LEVEL_PITCH_RADIANS, 0.0f, 0.0f, 0.0f, true, TIME_RECOVERY_MILLIS};
    TEST_ASSERT_TRUE(controller.clearESTOP(TIME_RECOVERY_MILLIS));
    TEST_ASSERT_EQUAL(RobotMode::BOOT_SOFT_START, controller.getMode());
}

/**
 * Runs all RobotController native unit tests.
 *
 * @return Unity test suite exit code
 */
int main() {
    UNITY_BEGIN();
    RUN_TEST(testSoftStartThenWalk);
    RUN_TEST(testRadioTimeoutFallsBackToStand);
    RUN_TEST(testExcessiveTiltTriggersESTOPAndCutsPWM);
    return UNITY_END();
}
