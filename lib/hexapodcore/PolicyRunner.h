#pragma once

#include "RobotTypes.h"

namespace hexapod {

/**
 * A non-owning view of exported MLP policy normalization statistics and layer weights.
 *
 * @author Adi
 */
struct PolicyWeightsView {

    const float* observationMean;
    const float* observationStd;
    const float* layer0Weights;
    const float* layer0Biases;
    const float* layer1Weights;
    const float* layer1Biases;
    const float* layer2Weights;
    const float* layer2Biases;
};

/**
 * A reinforcement learning policy runner that assembles observations, executes MLP inference, and tracks gait phase.
 *
 * @author Adi
 */
class PolicyRunner {

public:
    static constexpr float MOVING_COMMAND_THRESHOLD = 0.05f;
    static constexpr float STRAIGHT_YAW_THRESHOLD = 0.05f;
    static constexpr float MIN_YAW_HOLD_CORRECTION = -0.6f;
    static constexpr float MAX_YAW_HOLD_CORRECTION = 0.6f;
    static constexpr float MIN_OBSERVATION_STD = 1e-6f;
    static constexpr float MIN_NORMALIZED_OBSERVATION = -5.0f;
    static constexpr float MAX_NORMALIZED_OBSERVATION = 5.0f;
    static constexpr float MIN_ACTION = -1.0f;
    static constexpr float MAX_ACTION = 1.0f;
    static constexpr float SILU_DENOMINATOR_OFFSET = 1.0f;

    static constexpr int OBSERVATION_ROLL_INDEX = 0;
    static constexpr int OBSERVATION_PITCH_INDEX = 1;
    static constexpr int OBSERVATION_GYRO_X_INDEX = 2;
    static constexpr int OBSERVATION_GYRO_Y_INDEX = 3;
    static constexpr int OBSERVATION_GYRO_Z_INDEX = 4;
    static constexpr int OBSERVATION_FOOT_TOUCH_START_INDEX = 5;
    static constexpr int OBSERVATION_PREVIOUS_ACTION_START_INDEX = 11;
    static constexpr int OBSERVATION_PREVIOUS2_ACTION_START_INDEX = 29;
    static constexpr int OBSERVATION_COMMAND_VELOCITY_X_INDEX = 47;
    static constexpr int OBSERVATION_COMMAND_VELOCITY_Y_INDEX = 48;
    static constexpr int OBSERVATION_COMMAND_YAW_RATE_INDEX = 49;
    static constexpr int OBSERVATION_CLOCK_SIN_INDEX = 50;
    static constexpr int OBSERVATION_CLOCK_COS_INDEX = 51;

    /**
     * Constructs a PolicyRunner using the supplied weight view and timing parameters.
     *
     * @param weights         non-owning view of exported network parameters
     * @param dtSeconds       control timestep in seconds
     * @param gaitFrequencyHz gait clock frequency in hertz
     */
    explicit PolicyRunner(const PolicyWeightsView& weights,
                          float dtSeconds = CONTROL_DT_SECONDS,
                          float gaitFrequencyHz = GAIT_FREQUENCY_HZ);

    /**
     * Resets the gait phase, yaw error integrator, and action history of this PolicyRunner.
     */
    void reset();

    /**
     * Assembles the 52-element observation, runs neural network inference, and updates history on this PolicyRunner.
     *
     * @param imu     latest inertial measurement sample
     * @param touch   current binary foot contact states
     * @param command desired chassis velocity command
     * @return normalized action vector in the range [-1, 1]
     */
    ActionVector step(const IMUData& imu,
                      const FootTouch& touch,
                      const VelocityCommand& command);

    /**
     * Executes a pure forward pass through the 52-128-128-18 SiLU/tanh network of this PolicyRunner.
     *
     * @param observation input observation vector
     * @return normalized action vector in the range [-1, 1]
     */
    ActionVector infer(const ObservationVector& observation) const;

    /**
     * Returns the proportional yaw-hold gain configured on this PolicyRunner.
     *
     * @return proportional yaw-hold gain
     */
    float getYawHoldGain() const {
        return yawHoldKp;
    }

    /**
     * Sets the proportional yaw-hold gain for straight-line heading stabilization on this PolicyRunner.
     *
     * @param kp proportional gain; zero disables heading lock
     */
    void setYawHoldGain(float kp);

    /**
     * Returns the most recent observation vector assembled by this PolicyRunner.
     *
     * @return last assembled observation vector
     */
    const ObservationVector& getLastObservation() const {
        return lastObservation;
    }

    /**
     * Returns the most recent action vector produced by this PolicyRunner.
     *
     * @return last computed action vector
     */
    const ActionVector& getLastAction() const {
        return previousAction;
    }

    /**
     * Returns the current gait clock phase in radians of this PolicyRunner.
     *
     * @return gait phase in the range [0, 2*pi)
     */
    float getPhase() const {
        return phase;
    }

private:
    PolicyWeightsView weights;
    float dtSeconds;
    float gaitFrequencyHz;
    float yawHoldKp = 0.0f;

    float phase = 0.0f;
    float yawErrorRadians = 0.0f;
    ObservationVector lastObservation{};
    ActionVector previousAction{};
    ActionVector previous2Action{};

    /**
     * Computes the SiLU activation function.
     *
     * @param value input scalar
     * @return activated output value
     */
    static float silu(float value);

    /**
     * Clamps a scalar value to an inclusive range.
     *
     * @param value    input scalar
     * @param minValue lower inclusive bound
     * @param maxValue upper inclusive bound
     * @return clamped value
     */
    static float clampFloat(float value, float minValue, float maxValue);
};

}
