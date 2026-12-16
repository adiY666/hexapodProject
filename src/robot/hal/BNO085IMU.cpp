#include "BNO085IMU.h"

#include <cmath>
#include "Pins.h"

namespace hexapod::hal {

BNO085IMU::BNO085IMU(TwoWire& wire, uint8_t i2cAddress)
    : wire(wire), address(i2cAddress), bno(pins::IMU_RST) {
}

bool BNO085IMU::init() {
    wire.begin(pins::IMU_SDA, pins::IMU_SCL, I2C_CLOCK_HZ);
    if (!bno.begin_I2C(address, &wire))
        return false;
    return enableReports();
}

IMUData BNO085IMU::read(uint32_t nowMillis) {
    if (bno.wasReset())
        enableReports();

    bool updated = false;
    while (bno.getSensorEvent(&sensorValue)) {
        if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
            const auto& rotation = sensorValue.un.gameRotationVector;
            float rawRoll = 0.0f;
            float rawPitch = 0.0f;
            quaternionToRollPitch(rotation.real, rotation.i, rotation.j, rotation.k, rawRoll, rawPitch);
            latest.rollRadians = rawRoll - rollOffsetRadians;
            latest.pitchRadians = rawPitch - pitchOffsetRadians;
            updated = true;
        } else if (sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
            const auto& gyro = sensorValue.un.gyroscope;
            latest.gyroX = gyro.x;
            latest.gyroY = gyro.y;
            latest.gyroZ = gyro.z;
            updated = true;
        }
    }

    if (updated) {
        latest.valid = true;
        latest.timestampMillis = nowMillis;
    }
    return latest;
}

void BNO085IMU::quaternionToRollPitch(float qw,
                                      float qx,
                                      float qy,
                                      float qz,
                                      float& rollRadians,
                                      float& pitchRadians) {
    const float sinrCosp = QUATERNION_DOUBLE_FACTOR * (qw * qx + qy * qz);
    const float cosrCosp = QUATERNION_UNIT_NORM - QUATERNION_DOUBLE_FACTOR * (qx * qx + qy * qy);
    rollRadians = std::atan2(sinrCosp, cosrCosp);

    const float sinp = QUATERNION_DOUBLE_FACTOR * (qw * qy - qz * qx);
    if (std::fabs(sinp) >= QUATERNION_UNIT_NORM) {
        pitchRadians = std::copysign(MATH_HALF_PI, sinp);
        return;
    }
    pitchRadians = std::asin(sinp);
}

void BNO085IMU::tare() {
    rollOffsetRadians += latest.rollRadians;
    pitchOffsetRadians += latest.pitchRadians;
}

bool BNO085IMU::enableReports() {
    const bool rotationEnabled = bno.enableReport(SH2_GAME_ROTATION_VECTOR, REPORT_INTERVAL_MICROS);
    const bool gyroEnabled = bno.enableReport(SH2_GYROSCOPE_CALIBRATED, REPORT_INTERVAL_MICROS);
    return rotationEnabled && gyroEnabled;
}

}
