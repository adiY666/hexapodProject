#pragma once

#include "RobotTypes.h"

namespace hexapod {

/**
 * An abstract inertial measurement unit interface for orientation and gyro sensing.
 *
 * @author Adi
 */
class IIMU {

public:
    virtual ~IIMU() = default;

    /**
     * Initializes this IIMU hardware peripheral.
     *
     * @return true if initialization succeeded
     */
    virtual bool init() = 0;

    /**
     * Reads the latest inertial measurement sample from this IIMU.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return latest inertial measurement sample
     */
    virtual IMUData read(uint32_t nowMillis) = 0;
};

/**
 * An abstract foot contact sensor array interface for all six legs.
 *
 * @author Adi
 */
class IFootSensors {

public:
    virtual ~IFootSensors() = default;

    /**
     * Initializes this IFootSensors peripheral.
     *
     * @return true if initialization succeeded
     */
    virtual bool init() = 0;

    /**
     * Reads debounced binary foot contact values from this IFootSensors.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return binary contact states ordered as RF, RM, RR, LF, LM, LR
     */
    virtual FootTouch read(uint32_t nowMillis) = 0;
};

/**
 * An abstract servo bus interface capable of driving or disabling all joint actuators.
 *
 * @author Adi
 */
class IServoBus {

public:
    virtual ~IServoBus() = default;

    /**
     * Initializes this IServoBus hardware peripheral.
     *
     * @return true if initialization succeeded
     */
    virtual bool init() = 0;

    /**
     * Writes 12-bit PWM tick targets to all eighteen joints on this IServoBus.
     *
     * @param ticks target PWM ticks ordered by joint index
     */
    virtual void writeAll(const ServoTicks& ticks) = 0;

    /**
     * Immediately cuts PWM output across all channels of this IServoBus.
     */
    virtual void disableAll() = 0;
};

/**
 * An abstract remote command source interface for chassis velocity inputs.
 *
 * @author Adi
 */
class ICommandSource {

public:
    virtual ~ICommandSource() = default;

    /**
     * Initializes this ICommandSource hardware peripheral.
     *
     * @return true if initialization succeeded
     */
    virtual bool init() = 0;

    /**
     * Polls this ICommandSource for the latest valid velocity command.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return latest received velocity command
     */
    virtual VelocityCommand poll(uint32_t nowMillis) = 0;
};

/**
 * An abstract vision source interface for obstacle detection packets.
 *
 * @author Adi
 */
class IVisionSource {

public:
    virtual ~IVisionSource() = default;

    /**
     * Initializes this IVisionSource hardware peripheral.
     *
     * @return true if initialization succeeded
     */
    virtual bool init() = 0;

    /**
     * Polls this IVisionSource for the latest valid obstacle packet.
     *
     * @param nowMillis current monotonic timestamp in milliseconds
     * @return latest received obstacle state
     */
    virtual VisionObstacle poll(uint32_t nowMillis) = 0;
};

}
