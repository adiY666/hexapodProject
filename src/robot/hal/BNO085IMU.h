#pragma once

#include <Adafruit_BNO08x.h>
#include <Wire.h>
#include "HALInterfaces.h"

namespace hexapod::hal {

/**
 * An IMU driver reading game rotation vectors and calibrated gyroscope rates from a BNO085 over dedicated I2C1.
 *
 * @author Adi
 */
class BNO085IMU : public IIMU {

public:
    static constexpr uint8_t DEFAULT_I2C_ADDRESS = 0x4A;
    static constexpr uint32_t I2C_CLOCK_HZ = 400000;
    static constexpr long REPORT_INTERVAL_MICROS = 10000;
    static constexpr float QUATERNION_DOUBLE_FACTOR = 2.0f;
    static constexpr float QUATERNION_UNIT_NORM = 1.0f;

    /**
     * Constructs a BNO085IMU bound to an isolated I2C bus and device address.
     *
     * @param wire       I2C bus instance dedicated to the BNO085
     * @param i2cAddress 7-bit I2C address of the BNO085 sensor
     */
    explicit BNO085IMU(TwoWire& wire, uint8_t i2cAddress = DEFAULT_I2C_ADDRESS);

    /**
     * Initializes the I2C bus, connects to the BNO085, and enables sensor reports on this BNO085IMU.
     *
     * @return true if the sensor initialized and accepted report configurations
     */
    bool init() override;

    /**
     * Polls queued BNO085 events and returns the latest orientation and gyro sample from this BNO085IMU.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return latest inertial measurement sample
     */
    IMUData read(uint32_t nowMillis) override;

    /**
     * Captures the current roll and pitch of this BNO085IMU as the level zero-reference offset.
     */
    void tare();

private:
    TwoWire& wire;
    uint8_t address;
    Adafruit_BNO08x bno;
    sh2_SensorValue_t sensorValue{};

    IMUData latest{};
    float rollOffsetRadians = 0.0f;
    float pitchOffsetRadians = 0.0f;

    /**
     * Converts a unit quaternion into intrinsic roll and pitch angles matching the simulation frame.
     *
     * @param qw           scalar component of the quaternion
     * @param qx           x-axis imaginary component of the quaternion
     * @param qy           y-axis imaginary component of the quaternion
     * @param qz           z-axis imaginary component of the quaternion
     * @param rollRadians  output roll angle in radians
     * @param pitchRadians output pitch angle in radians
     */
    static void quaternionToRollPitch(float qw,
                                      float qx,
                                      float qy,
                                      float qz,
                                      float& rollRadians,
                                      float& pitchRadians);

    /**
     * Enables the game rotation vector and calibrated gyroscope reports on this BNO085IMU.
     *
     * @return true if both sensor reports were enabled
     */
    bool enableReports();
};

}
