#include "policy_runner.h"
#include <cmath>

namespace hexapod {

PolicyRunner::PolicyRunner(const PolicyWeightsView& weights, float dt, float gait_freq_hz)
    : weights_(weights), dt_(dt), gait_freq_hz_(gait_freq_hz) {
    reset();
}

void PolicyRunner::reset() {
    phase_ = 0.0f;
    yaw_error_rad_ = 0.0f;
    last_obs_.fill(0.0f);
    prev_action_.fill(0.0f);
    prev2_action_.fill(0.0f);
}

void PolicyRunner::setYawHoldGain(float kp) {
    yaw_hold_kp_ = kp;
}

float PolicyRunner::silu(float x) {
    return x / (1.0f + std::exp(-x));
}

float PolicyRunner::clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

ActionVector PolicyRunner::step(const ImuData& imu,
                                const FootTouch& touch,
                                const VelocityCmd& cmd) {
    VelocityCmd eff_cmd = cmd;
    const float cmd_norm = std::sqrt(eff_cmd.vx * eff_cmd.vx +
                                     eff_cmd.vy * eff_cmd.vy +
                                     eff_cmd.yaw_rate * eff_cmd.yaw_rate);
    const bool is_moving = cmd_norm > 0.05f;

    // Optional hardware yaw-hold during straight-line walking
    const bool is_straight = is_moving && (std::fabs(eff_cmd.yaw_rate) < 0.05f);
    if (yaw_hold_kp_ > 0.0f && is_straight) {
        yaw_error_rad_ += imu.gyro_z * dt_;
        eff_cmd.yaw_rate = clampf(-yaw_hold_kp_ * yaw_error_rad_, -0.6f, 0.6f);
    } else {
        yaw_error_rad_ = 0.0f;
    }

    // Advance 25 Hz gait clock (matches Colab Cell 5 order)
    phase_ = std::fmod(phase_ + 2.0f * kPi * gait_freq_hz_ * dt_, 2.0f * kPi);
    const float clock_sin = is_moving ? std::sin(phase_) : 0.0f;
    const float clock_cos = is_moving ? std::cos(phase_) : 0.0f;

    // Assemble 52-float observation vector in exact simulation order
    ObsVector obs{};
    obs[0] = imu.roll_rad;
    obs[1] = imu.pitch_rad;
    obs[2] = imu.gyro_x;
    obs[3] = imu.gyro_y;
    obs[4] = imu.gyro_z;
    for (int i = 0; i < kNumLegs; ++i) {
        obs[5 + i] = touch[i];
    }
    for (int i = 0; i < kActDim; ++i) {
        obs[11 + i] = prev_action_[i];
        obs[29 + i] = prev2_action_[i];
    }
    obs[47] = eff_cmd.vx;
    obs[48] = eff_cmd.vy;
    obs[49] = eff_cmd.yaw_rate;
    obs[50] = clock_sin;
    obs[51] = clock_cos;

    last_obs_ = obs;
    ActionVector action = infer(obs);

    prev2_action_ = prev_action_;
    prev_action_ = action;
    return action;
}

ActionVector PolicyRunner::infer(const ObsVector& obs) const {
    float x_norm[kObsDim];
    for (int i = 0; i < kObsDim; ++i) {
        const float denom = (weights_.obs_std[i] > 1e-6f) ? weights_.obs_std[i] : 1e-6f;
        x_norm[i] = clampf((obs[i] - weights_.obs_mean[i]) / denom, -5.0f, 5.0f);
    }

    float h0[kHiddenDim];
    for (int j = 0; j < kHiddenDim; ++j) {
        float acc = weights_.b0[j];
        const float* row = weights_.w0 + j * kObsDim;
        for (int i = 0; i < kObsDim; ++i) {
            acc += row[i] * x_norm[i];
        }
        h0[j] = silu(acc);
    }

    float h1[kHiddenDim];
    for (int j = 0; j < kHiddenDim; ++j) {
        float acc = weights_.b1[j];
        const float* row = weights_.w1 + j * kHiddenDim;
        for (int i = 0; i < kHiddenDim; ++i) {
            acc += row[i] * h0[i];
        }
        h1[j] = silu(acc);
    }

    ActionVector out{};
    for (int j = 0; j < kActDim; ++j) {
        float acc = weights_.b2[j];
        const float* row = weights_.w2 + j * kHiddenDim;
        for (int i = 0; i < kHiddenDim; ++i) {
            acc += row[i] * h1[i];
        }
        out[j] = clampf(std::tanh(acc), -1.0f, 1.0f);
    }
    return out;
}

}
