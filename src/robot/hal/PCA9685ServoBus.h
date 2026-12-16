#pragma once

#include <Adafruit_PWMServoDriver.h>
#include <Wire.h>
#include <array>
#include <cstddef>
#include "HALInterfaces.h"
#include "JointMapper.h"

namespace hexapod::hal {

/**
 * A servo bus driver controlling three daisy-chained PCA9685 boards over I2C0.
 *
 * @author Adi
 */
class PCA9685ServoBus : public IServoBus {

public:
    static constexpr size_t NUM_BOARDS = 3;
    static constexpr uint8_t CHANNELS_PER_BOARD = 16;
    static constexpr uint32_t I2C_CLOCK_HZ = 400000;
    static constexpr uint32_t OSCILLATOR_FREQUENCY_HZ = 27000000;
    static constexpr float SERVO_PWM_FREQUENCY_HZ = 50.0f;
    static constexpr uint16_t PWM_ON_TICK = 0;
    static constexpr uint16_t PWM_FULL_OFF_TICK = 4096;

    /**
     * Constructs a PCA9685ServoBus bound to an I2C bus and joint wiring map.
     *
     * @param wire    I2C bus instance used to communicate with the PCA9685 boards
     * @param configs joint configuration array providing board and channel indices
     */
    PCA9685ServoBus(TwoWire& wire, const JointMapper::ConfigArray& configs);

    /**
     * Initializes the I2C bus and configures all three PCA9685 boards at 50 Hz on this PCA9685ServoBus.
     *
     * @return true if all three boards acknowledged initialization
     */
    bool init() override;

    /**
     * Writes 12-bit PWM ticks for all eighteen joints through this PCA9685ServoBus.
     *
     * @param ticks target PWM ticks ordered by joint index
     */
    void writeAll(const ServoTicks& ticks) override;

    /**
     * Disables PWM output on every channel of all boards managed by this PCA9685ServoBus.
     */
    void disableAll() override;

    /**
     * Writes a single 12-bit PWM tick value to a specific board and channel on this PCA9685ServoBus.
     *
     * @param boardIndex zero-based PCA9685 board index in [0, 2]
     * @param channel    zero-based channel index in [0, 15]
     * @param ticks      target 12-bit PWM tick count
     */
    void writeSingle(uint8_t boardIndex, uint8_t channel, uint16_t ticks);

private:
    TwoWire& wire;
    const JointMapper::ConfigArray& configs;
    std::array<Adafruit_PWMServoDriver, NUM_BOARDS> boards;
    bool initialized = false;
};

}
