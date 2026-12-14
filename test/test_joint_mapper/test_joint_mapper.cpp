#include <unity.h>
#include "joint_mapper.h"

using namespace hexapod;

void setUp(void) {}
void tearDown(void) {}

void test_neutral_ticks_is_1500us() {
    JointMapper mapper;
    JointAngles zero{};
    ServoTicks ticks = mapper.anglesToTicks(zero);
    // 1500 us * 4096 / 20000 us = 307.2 -> 307
    for (int i = 0; i < kActDim; ++i) {
        TEST_ASSERT_EQUAL_UINT16(307, ticks[i]);
    }
}

void test_clamping_and_direction_inversion() {
    auto cfg = JointMapper::makeDefaultConfigs();
    cfg[0].direction = -1.0f; // Invert RF coxa
    JointMapper mapper(cfg, /*max_rad_per_sec=*/100.0f); // Disable slew for test

    ActionVector act{};
    act[0] = 5.0f; // Overshoot should clamp to action=1.0 -> 0.55 rad

    JointAngles ang = mapper.actionToAngles(act, kControlDt);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.55f, ang[0]);

    ServoTicks ticks = mapper.anglesToTicks(ang);
    // Inverted: pulse_us = 1500 - 0.55 * 636.62 = 1149.86 us -> ~235 ticks
    TEST_ASSERT_UINT16_WITHIN(2, 235, ticks[0]);
}

void test_slew_rate_limits_sudden_jump() {
    JointMapper mapper(JointMapper::makeDefaultConfigs(), /*max_rad_per_sec=*/2.5f);
    ActionVector act{};
    act[1] = 1.0f; // Target femur = 0.75 rad, max step at 25Hz = 2.5 * 0.04 = 0.10 rad

    JointAngles step1 = mapper.actionToAngles(act, kControlDt);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.10f, step1[1]);

    JointAngles step2 = mapper.actionToAngles(act, kControlDt);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.20f, step2[1]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_neutral_ticks_is_1500us);
    RUN_TEST(test_clamping_and_direction_inversion);
    RUN_TEST(test_slew_rate_limits_sudden_jump);
    return UNITY_END();
}
