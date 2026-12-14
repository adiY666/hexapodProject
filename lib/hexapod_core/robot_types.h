#pragma once
#include <array>
#include <cstdint>

namespace hexapod {

constexpr int kNumLegs      = 6;
constexpr int kJointsPerLeg = 3;
constexpr int kActDim       = kNumLegs * kJointsPerLeg; // 18
constexpr int kObsDim       = 52;
constexpr int kHiddenDim    = 128;

constexpr float kPi         = 3.14159265358979323846f;
constexpr float kControlDt  = 0.04f; // 25 Hz
constexpr float kGaitFreqHz = 1.5f;

// Leg indices matching Colab LEG_SPECS order
enum LegIndex : uint8_t {
    LEG_RF = 0,
    LEG_RM = 1,
    LEG_RR = 2,
    LEG_LF = 3,
    LEG_LM = 4,
    LEG_LR = 5
};

enum class RobotMode : uint8_t {
    BOOT_SOFT_START = 0,
    STAND_IDLE      = 1,
    WALK_POLICY     = 2,
    CALIBRATION     = 3,
    E_STOP          = 4
};

enum class FaultCode : uint8_t {
    NONE          = 0,
    TILT_EXCEEDED = 1,
    IMU_TIMEOUT   = 2,
    RADIO_TIMEOUT = 3,
    USER_ESTOP    = 4
};

using ObsVector    = std::array<float, kObsDim>;
using ActionVector = std::array<float, kActDim>;
using JointAngles  = std::array<float, kActDim>;
using ServoTicks   = std::array<uint16_t, kActDim>;
using FootTouch    = std::array<float, kNumLegs>; // 0.0f or 1.0f

struct ImuData {
    float roll_rad  = 0.0f;
    float pitch_rad = 0.0f;
    float gyro_x    = 0.0f; // rad/s
    float gyro_y    = 0.0f;
    float gyro_z    = 0.0f;
    bool valid      = false;
    uint32_t timestamp_ms = 0;
};

struct VelocityCmd {
    float vx       = 0.0f; // m/s  [-0.35, 0.55]
    float vy       = 0.0f; // m/s  [-0.30, 0.30]
    float yaw_rate = 0.0f; // rad/s [-1.0, 1.0]
    bool estop     = false;
    bool valid     = false;
    uint32_t timestamp_ms = 0;
};

struct VisionObstacle {
    uint8_t mask     = 0;    // bit0=left, bit1=center, bit2=right
    float turn_bias  = 0.0f; // suggested yaw_rate override
    bool valid       = false;
    uint32_t timestamp_ms = 0;
};

struct JointConfig {
    uint8_t board_idx  = 0;       // 0=0x40 (front), 1=0x41 (mid), 2=0x42 (rear)
    uint8_t channel    = 0;       // 0..15 on PCA9685
    float action_scale = 0.55f;   // Colab ACTION_SCALE_LIST
    float min_rad      = -0.60f;  // Mechanical joint limit (rad)
    float max_rad      =  0.60f;
    float direction    =  1.0f;   // +1.0f or -1.0f depending on horn mounting
    float zero_us      = 1500.0f; // Calibrated neutral pulse width
    float us_per_rad   = 636.62f; // 2000 us / pi rad for standard 180-deg MG996R
    float min_us       = 550.0f;  // Hard servo safety floor
    float max_us       = 2450.0f; // Hard servo safety ceiling
};

}
