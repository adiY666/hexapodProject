#pragma once
#include "robot_types.h"

namespace hexapod {

    class IImu {
    public:
        virtual ~IImu() = default;
        virtual bool init() = 0;
        virtual ImuData read(uint32_t now_ms) = 0;
    };

    class IFootSensors {
    public:
        virtual ~IFootSensors() = default;
        virtual bool init() = 0;
        virtual FootTouch read(uint32_t now_ms) = 0;
    };

    class IServoBus {
    public:
        virtual ~IServoBus() = default;
        virtual bool init() = 0;
        virtual void writeAll(const ServoTicks& ticks) = 0;
        virtual void disableAll() = 0; // Immediate PWM cut on E-STOP
    };

    class ICommandSource {
    public:
        virtual ~ICommandSource() = default;
        virtual bool init() = 0;
        virtual VelocityCmd poll(uint32_t now_ms) = 0;
    };

    class IVisionSource {
    public:
        virtual ~IVisionSource() = default;
        virtual bool init() = 0;
        virtual VisionObstacle poll(uint32_t now_ms) = 0;
    };

}
