#pragma once

#include "HALInterfaces.h"

namespace hexapod {

/**
 * A mock IMU implementation for PC unit testing.
 *
 * @author Adi
 */
class MockIMU : public IIMU {

public:
    bool initSucceeded = true;
    IMUData nextData{};

    /**
     * Returns the configured initialization result for this MockIMU.
     *
     * @return configured initialization status
     */
    bool init() override {
        return initSucceeded;
    }

    /**
     * Returns the injected IMU sample from this MockIMU.
     *
     * @param nowMillis unused monotonic timestamp in milliseconds
     * @return injected inertial measurement sample
     */
    IMUData read(uint32_t nowMillis) override {
        (void) nowMillis;
        return nextData;
    }
};

/**
 * A mock foot contact sensor array for PC unit testing.
 *
 * @author Adi
 */
class MockFootSensors : public IFootSensors {

public:
    static constexpr float DEFAULT_CONTACT = 1.0f;

    bool initSucceeded = true;
    FootTouch nextTouch = {
        DEFAULT_CONTACT, DEFAULT_CONTACT, DEFAULT_CONTACT,
        DEFAULT_CONTACT, DEFAULT_CONTACT, DEFAULT_CONTACT
    };

    /**
     * Returns the configured initialization result for this MockFootSensors.
     *
     * @return configured initialization status
     */
    bool init() override {
        return initSucceeded;
    }

    /**
     * Returns the injected foot contact states from this MockFootSensors.
     *
     * @param nowMillis unused monotonic timestamp in milliseconds
     * @return injected foot contact array
     */
    FootTouch read(uint32_t nowMillis) override {
        (void) nowMillis;
        return nextTouch;
    }
};

/**
 * A mock servo bus capturing PWM writes and disable events for PC unit testing.
 *
 * @author Adi
 */
class MockServoBus : public IServoBus {

public:
    bool initSucceeded = true;
    bool enabled = false;
    int writeCount = 0;
    int disableCount = 0;
    ServoTicks lastTicks{};

    /**
     * Sets enabled status according to initSucceeded on this MockServoBus.
     *
     * @return configured initialization status
     */
    bool init() override {
        enabled = initSucceeded;
        return initSucceeded;
    }

    /**
     * Records the supplied servo ticks and increments the write counter on this MockServoBus.
     *
     * @param ticks target PWM ticks written to this MockServoBus
     */
    void writeAll(const ServoTicks& ticks) override {
        enabled = true;
        lastTicks = ticks;
        ++writeCount;
    }

    /**
     * Marks outputs disabled and increments the disable counter on this MockServoBus.
     */
    void disableAll() override {
        enabled = false;
        ++disableCount;
    }
};

/**
 * A mock remote command source for PC unit testing.
 *
 * @author Adi
 */
class MockCommandSource : public ICommandSource {

public:
    bool initSucceeded = true;
    VelocityCommand nextCommand{};

    /**
     * Returns the configured initialization result for this MockCommandSource.
     *
     * @return configured initialization status
     */
    bool init() override {
        return initSucceeded;
    }

    /**
     * Returns the injected velocity command from this MockCommandSource.
     *
     * @param nowMillis unused monotonic timestamp in milliseconds
     * @return injected velocity command
     */
    VelocityCommand poll(uint32_t nowMillis) override {
        (void) nowMillis;
        return nextCommand;
    }
};

/**
 * A mock vision obstacle source for PC unit testing.
 *
 * @author Adi
 */
class MockVisionSource : public IVisionSource {

public:
    bool initSucceeded = true;
    VisionObstacle nextObstacle{};

    /**
     * Returns the configured initialization result for this MockVisionSource.
     *
     * @return configured initialization status
     */
    bool init() override {
        return initSucceeded;
    }

    /**
     * Returns the injected vision obstacle sample from this MockVisionSource.
     *
     * @param nowMillis unused monotonic timestamp in milliseconds
     * @return injected obstacle sample
     */
    VisionObstacle poll(uint32_t nowMillis) override {
        (void) nowMillis;
        return nextObstacle;
    }
};

}
