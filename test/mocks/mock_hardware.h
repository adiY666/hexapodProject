#pragma once
#include "../../lib/hexapod_core/hal_interfaces.h"

namespace hexapod {

    class MockImu : public IImu {
    public:
        bool init_ok = true;
        ImuData next_data{};

        bool init() override { return init_ok; }
        ImuData read(uint32_t /*now_ms*/) override { return next_data; }
    };

    class MockFootSensors : public IFootSensors {
    public:
        bool init_ok = true;
        FootTouch next_touch = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};

        bool init() override { return init_ok; }
        FootTouch read(uint32_t /*now_ms*/) override { return next_touch; }
    };

    class MockServoBus : public IServoBus {
    public:
        bool init_ok = true;
        bool enabled = false;
        int write_count = 0;
        int disable_count = 0;
        ServoTicks last_ticks{};

        bool init() override {
            enabled = init_ok;
            return init_ok;
        }

        void writeAll(const ServoTicks& ticks) override {
            enabled = true;
            last_ticks = ticks;
            ++write_count;
        }

        void disableAll() override {
            enabled = false;
            ++disable_count;
        }
    };

    class MockCommandSource : public ICommandSource {
    public:
        bool init_ok = true;
        VelocityCmd next_cmd{};

        bool init() override { return init_ok; }
        VelocityCmd poll(uint32_t /*now_ms*/) override { return next_cmd; }
    };

    class MockVisionSource : public IVisionSource {
    public:
        bool init_ok = true;
        VisionObstacle next_obs{};

        bool init() override { return init_ok; }
        VisionObstacle poll(uint32_t /*now_ms*/) override { return next_obs; }
    };

}
