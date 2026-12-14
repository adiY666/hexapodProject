#pragma once
#include "robot_types.h"

namespace hexapod {

    // Non-owning view into exported policy weights.
    // Matrices are stored row-major as [out_dim * in_dim] for fast ESP32 cache access.
    struct PolicyWeightsView {
        const float* obs_mean; // [52]
        const float* obs_std;  // [52]
        const float* w0;       // [128 * 52]
        const float* b0;       // [128]
        const float* w1;       // [128 * 128]
        const float* b1;       // [128]
        const float* w2;       // [18 * 128]
        const float* b2;       // [18]
    };

    class PolicyRunner {
    public:
        explicit PolicyRunner(const PolicyWeightsView& weights,
                              float dt = kControlDt,
                              float gait_freq_hz = kGaitFreqHz);

        void reset();
        void setYawHoldGain(float kp); // 0.0f disables heading lock (pure sim match)

        // Builds the 52-float observation, runs the MLP, and updates internal history.
        ActionVector step(const ImuData& imu,
                          const FootTouch& touch,
                          const VelocityCmd& cmd);

        // Direct MLP forward pass (useful for verifying exact numerical match vs Colab).
        ActionVector infer(const ObsVector& obs) const;

        const ObsVector& lastObs() const { return last_obs_; }
        const ActionVector& lastAction() const { return prev_action_; }
        float phase() const { return phase_; }

    private:
        static float silu(float x);
        static float clampf(float x, float lo, float hi);

        PolicyWeightsView weights_;
        float dt_;
        float gait_freq_hz_;
        float yaw_hold_kp_ = 0.0f;

        float phase_         = 0.0f;
        float yaw_error_rad_ = 0.0f;
        ObsVector last_obs_{};
        ActionVector prev_action_{};
        ActionVector prev2_action_{};
    };

}
