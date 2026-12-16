#include "PolicyRunner.h"

#include <cmath>

namespace hexapod {

PolicyRunner::PolicyRunner(const PolicyWeightsView& weights, float dtSeconds, float gaitFrequencyHz)
    : weights(weights), dtSeconds(dtSeconds), gaitFrequencyHz(gaitFrequencyHz) {
    reset();
}

void PolicyRunner::reset() {
    phase = 0.0f;
    yawErrorRadians = 0.0f;
    lastObservation.fill(0.0f);
    previousAction.fill(0.0f);
    previous2Action.fill(0.0f);
}

ActionVector PolicyRunner::step(const IMUData& imu,
                                const FootTouch& touch,
                                const VelocityCommand& command) {
    VelocityCommand effectiveCommand = command;
    const float commandNorm = std::sqrt(effectiveCommand.velocityX * effectiveCommand.velocityX +
                                        effectiveCommand.velocityY * effectiveCommand.velocityY +
                                        effectiveCommand.yawRate * effectiveCommand.yawRate);
    const bool isMoving = commandNorm > MOVING_COMMAND_THRESHOLD;
    const bool isStraight = isMoving && (std::fabs(effectiveCommand.yawRate) < STRAIGHT_YAW_THRESHOLD);

    if (yawHoldKp > 0.0f && isStraight) {
        yawErrorRadians += imu.gyroZ * dtSeconds;
        effectiveCommand.yawRate = clampFloat(
            -yawHoldKp * yawErrorRadians,
            MIN_YAW_HOLD_CORRECTION,
            MAX_YAW_HOLD_CORRECTION
        );
    } else {
        yawErrorRadians = 0.0f;
    }

    phase = std::fmod(phase + MATH_TWO_PI * gaitFrequencyHz * dtSeconds, MATH_TWO_PI);
    const float clockSin = isMoving ? std::sin(phase) : 0.0f;
    const float clockCos = isMoving ? std::cos(phase) : 0.0f;

    ObservationVector observation{};
    observation[OBSERVATION_ROLL_INDEX] = imu.rollRadians;
    observation[OBSERVATION_PITCH_INDEX] = imu.pitchRadians;
    observation[OBSERVATION_GYRO_X_INDEX] = imu.gyroX;
    observation[OBSERVATION_GYRO_Y_INDEX] = imu.gyroY;
    observation[OBSERVATION_GYRO_Z_INDEX] = imu.gyroZ;
    for (int i = 0; i < NUM_LEGS; ++i) {
        observation[OBSERVATION_FOOT_TOUCH_START_INDEX + i] = touch[i];
    }
    for (int i = 0; i < ACTION_DIM; ++i) {
        observation[OBSERVATION_PREVIOUS_ACTION_START_INDEX + i] = previousAction[i];
        observation[OBSERVATION_PREVIOUS2_ACTION_START_INDEX + i] = previous2Action[i];
    }
    observation[OBSERVATION_COMMAND_VELOCITY_X_INDEX] = effectiveCommand.velocityX;
    observation[OBSERVATION_COMMAND_VELOCITY_Y_INDEX] = effectiveCommand.velocityY;
    observation[OBSERVATION_COMMAND_YAW_RATE_INDEX] = effectiveCommand.yawRate;
    observation[OBSERVATION_CLOCK_SIN_INDEX] = clockSin;
    observation[OBSERVATION_CLOCK_COS_INDEX] = clockCos;

    lastObservation = observation;
    const ActionVector action = infer(observation);

    previous2Action = previousAction;
    previousAction = action;
    return action;
}

ActionVector PolicyRunner::infer(const ObservationVector& observation) const {
    std::array<float, OBSERVATION_DIM> normalizedObservation{};
    for (int i = 0; i < OBSERVATION_DIM; ++i) {
        const float stdValue = weights.observationStd[i];
        const float denominator = (stdValue > MIN_OBSERVATION_STD) ? stdValue : MIN_OBSERVATION_STD;
        normalizedObservation[i] = clampFloat(
            (observation[i] - weights.observationMean[i]) / denominator,
            MIN_NORMALIZED_OBSERVATION,
            MAX_NORMALIZED_OBSERVATION
        );
    }

    std::array<float, HIDDEN_DIM> hidden0{};
    for (int j = 0; j < HIDDEN_DIM; ++j) {
        float accumulator = weights.layer0Biases[j];
        const float* row = weights.layer0Weights + j * OBSERVATION_DIM;
        for (int i = 0; i < OBSERVATION_DIM; ++i) {
            accumulator += row[i] * normalizedObservation[i];
        }
        hidden0[j] = silu(accumulator);
    }

    std::array<float, HIDDEN_DIM> hidden1{};
    for (int j = 0; j < HIDDEN_DIM; ++j) {
        float accumulator = weights.layer1Biases[j];
        const float* row = weights.layer1Weights + j * HIDDEN_DIM;
        for (int i = 0; i < HIDDEN_DIM; ++i) {
            accumulator += row[i] * hidden0[i];
        }
        hidden1[j] = silu(accumulator);
    }

    ActionVector output{};
    for (int j = 0; j < ACTION_DIM; ++j) {
        float accumulator = weights.layer2Biases[j];
        const float* row = weights.layer2Weights + j * HIDDEN_DIM;
        for (int i = 0; i < HIDDEN_DIM; ++i) {
            accumulator += row[i] * hidden1[i];
        }
        output[j] = clampFloat(std::tanh(accumulator), MIN_ACTION, MAX_ACTION);
    }
    return output;
}

float PolicyRunner::silu(float value) {
    return value / (SILU_DENOMINATOR_OFFSET + std::exp(-value));
}

void PolicyRunner::setYawHoldGain(float kp) {
    yawHoldKp = kp;
}

float PolicyRunner::clampFloat(float value, float minValue, float maxValue) {
    if (value < minValue)
        return minValue;
    if (value > maxValue)
        return maxValue;
    return value;
}

}
