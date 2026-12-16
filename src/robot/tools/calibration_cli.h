#pragma once
#include <Arduino.h>
#include <atomic>
#include "joint_mapper.h"
#include "robot_controller.h"
#include "../hal/bno085_imu.h"
#include "../hal/foot_sensors.h"
#include "../hal/pca9685_bus.h"

namespace hexapod::tools {

    class CalibrationCli {
    public:
        CalibrationCli(Stream& io,
                       JointMapper& mapper,
                       hal::Pca9685ServoBus& servos,
                       hal::Bno085Imu& imu,
                       hal::GpioFootSensors& feet,
                       RobotController& controller,
                       SemaphoreHandle_t hw_mutex);

        // Loads saved zero_us and direction trims from ESP32 NVS flash on boot.
        bool loadFromNvs();
        bool saveToNvs();
        void resetNvs();

        // Non-blocking line reader; call periodically from Core 0 task.
        void poll();

        // True while in calibration mode (Core 1 pauses the 25 Hz policy loop).
        bool isCalibrating() const { return calibrating_.load(); }

    private:
        void handleCommand(const char* line);
        void printHelp();
        void printConfig();
        void printSensors();

        Stream& io_;
        JointMapper& mapper_;
        hal::Pca9685ServoBus& servos_;
        hal::Bno085Imu& imu_;
        hal::GpioFootSensors& feet_;
        RobotController& controller_;
        SemaphoreHandle_t hw_mutex_;

        std::atomic<bool> calibrating_{false};
        char line_buf_[96]{};
        size_t line_len_ = 0;
    };

}
