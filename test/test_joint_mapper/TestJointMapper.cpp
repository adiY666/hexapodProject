#include <unity.h>
#include "JointMapper.h"

using namespace hexapod;

namespace {

constexpr uint16_t EXPECTED_NEUTRAL_TICKS = 307;
constexpr uint16_t EXPECTED_INVERTED_TICKS = 235;
constexpr uint16_t TICK_TOLERANCE = 2;
constexpr float FLOAT_TOLERANCE = 1e-5f;
constexpr float DISABLED_SLEW_RATE = 100.0f;
constexpr float INVERTED_DIRECTION = -1.0f;
constexpr float OVERSHOOT_ACTION = 5.0f;
constexpr float FULL_POSITIVE_ACTION = 1.0f;
constexpr float TEST_SLEW_RATE = 2.5f;
constexpr float EXPECTED_STEP1_RADIANS = 0.10f;
constexpr float EXPECTED_STEP2_RADIANS = 0.20f;
constexpr int RIGHT_FRONT_COXA_INDEX = 0;
constexpr int RIGHT_FRONT_FEMUR_INDEX = 1;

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
 * Verifies that zero joint angles map to the 1500-microsecond neutral tick count across all joints.
 */
void testNeutralTicksIs1500Micros() {
    JointMapper mapper;
    JointAngles zeroAngles{};
    const ServoTicks ticks = mapper.anglesToTicks(zeroAngles);
    for (int i = 0; i < ACTION_DIM; ++i) {
        TEST_ASSERT_EQUAL_UINT16(EXPECTED_NEUTRAL_TICKS, ticks[i]);
    }
}

/**
 * Verifies that oversized actions clamp to mechanical limits and respect inverted joint direction signs.
 */
void testClampingAndDirectionInversion() {
    JointMapper::ConfigArray configs = JointMapper::makeDefaultConfigs();
    configs[RIGHT_FRONT_COXA_INDEX].direction = INVERTED_DIRECTION;
    JointMapper mapper(configs, DISABLED_SLEW_RATE);

    ActionVector action{};
    action[RIGHT_FRONT_COXA_INDEX] = OVERSHOOT_ACTION;

    const JointAngles angles = mapper.actionToAngles(action, CONTROL_DT_SECONDS);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, JointMapper::COXA_ACTION_SCALE, angles[RIGHT_FRONT_COXA_INDEX]);

    const ServoTicks ticks = mapper.anglesToTicks(angles);
    TEST_ASSERT_UINT16_WITHIN(TICK_TOLERANCE, EXPECTED_INVERTED_TICKS, ticks[RIGHT_FRONT_COXA_INDEX]);
}

/**
 * Verifies that slew-rate limiting caps angular travel per control tick on sudden step commands.
 */
void testSlewRateLimitsSuddenJump() {
    JointMapper mapper(JointMapper::makeDefaultConfigs(), TEST_SLEW_RATE);
    ActionVector action{};
    action[RIGHT_FRONT_FEMUR_INDEX] = FULL_POSITIVE_ACTION;

    const JointAngles step1 = mapper.actionToAngles(action, CONTROL_DT_SECONDS);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, EXPECTED_STEP1_RADIANS, step1[RIGHT_FRONT_FEMUR_INDEX]);

    const JointAngles step2 = mapper.actionToAngles(action, CONTROL_DT_SECONDS);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_TOLERANCE, EXPECTED_STEP2_RADIANS, step2[RIGHT_FRONT_FEMUR_INDEX]);
}

/**
 * Runs all JointMapper native unit tests.
 *
 * @return Unity test suite exit code
 */
int main() {
    UNITY_BEGIN();
    RUN_TEST(testNeutralTicksIs1500Micros);
    RUN_TEST(testClampingAndDirectionInversion);
    RUN_TEST(testSlewRateLimitsSuddenJump);
    return UNITY_END();
}
