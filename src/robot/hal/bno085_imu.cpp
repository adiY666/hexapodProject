#include "bno085_imu.h"
#include <cmath>
#include "pins.h"

namespace hexapod::hal {

Bno085Imu::Bno085Imu(TwoWire& wire, uint8_t i2c_addr)
    : wire_(wire), addr_(i2c_addr), bno_(Pins::IMU_RST) {}

bool Bno085Imu::init() {
    wire_.begin(Pins::IMU_SDA, Pins::IMU_SCL, 400000);
    if (!bno_.begin_I2C(addr_, &wire_)) {
        return false;
    }
    return enableReports();
}

bool Bno085Imu::enableReports() {
    // 100 Hz (10,000 us) gives fresh samples every 25 Hz (40 ms) control tick
    const bool ok_rot  = bno_.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);
    const bool ok_gyro = bno_.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);
    return ok_rot && ok_gyro;
}

void Bno085Imu::quatToRollPitch(float qw, float qx, float qy, float qz,
                                float& roll, float& pitch) {
    const float sinr_cosp = 2.0f * (qw * qx + qy * qz);
    const float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    const float sinp = 2.0f * (qw * qy - qz * qx);
    if (std::fabs(sinp) >= 1.0f) {
        pitch = std::copysign(kPi * 0.5f, sinp);
    } else {
        pitch = std::asin(sinp);
    }
}

void Bno085Imu::tare() {
    roll_offset_  += latest_.roll_rad;
    pitch_offset_ += latest_.pitch_rad;
}

ImuData Bno085Imu::read(uint32_t now_ms) {
    if (bno_.wasReset()) {
        enableReports();
    }

    bool updated = false;
    while (bno_.getSensorEvent(&sensor_value_)) {
        if (sensor_value_.sensorId == SH2_GAME_ROTATION_VECTOR) {
            const auto& r = sensor_value_.un.gameRotationVector;
            float raw_roll = 0.0f, raw_pitch = 0.0f;
            quatToRollPitch(r.real, r.i, r.j, r.k, raw_roll, raw_pitch);
            latest_.roll_rad  = raw_roll - roll_offset_;
            latest_.pitch_rad = raw_pitch - pitch_offset_;
            updated = true;
        } else if (sensor_value_.sensorId == SH2_GYROSCOPE_CALIBRATED) {
            const auto& g = sensor_value_.un.gyroscope;
            latest_.gyro_x = g.x;
            latest_.gyro_y = g.y;
            latest_.gyro_z = g.z;
            updated = true;
        }
    }

    if (updated) {
        latest_.valid = true;
        latest_.timestamp_ms = now_ms;
    }
    return latest_;
}

}
