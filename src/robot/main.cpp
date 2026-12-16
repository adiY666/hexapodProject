#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

#include "hal/bno085_imu.h"
#include "hal/foot_sensors.h"
#include "hal/nrf24_link.h"
#include "hal/pca9685_bus.h"
#include "hal/vision_uart.h"
#include "joint_mapper.h"
#include "policy_runner.h"
#include "policy_weights.h"
#include "robot_controller.h"
#include "tools/calibration_cli.h"

namespace {

using namespace hexapod;

constexpr uint32_t kControlPeriodMs = 40; // 25 Hz
constexpr uint32_t kTelemetryMs     = 500;
constexpr float kYawHoldKp          = 1.2f;

SemaphoreHandle_t g_hw_mutex = nullptr;

// Core algorithm objects
JointMapper g_mapper;
PolicyRunner g_policy(weights::getView());

// Hardware HAL drivers
hal::Pca9685ServoBus g_servos(Wire, g_mapper.configs());
hal::Bno085Imu g_imu(Wire1);
hal::GpioFootSensors g_feet;
hal::Nrf24Link g_radio(SPI);
hal::VisionUartLink g_vision(Serial1);

// Supervisory FSM + USB CLI
RobotController g_controller(g_imu, g_feet, g_servos, g_radio, g_policy, g_mapper, &g_vision);
tools::CalibrationCli* g_cli = nullptr;

void controlTask(void* /*pvParameters*/) {
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(kControlPeriodMs);

    for (;;) {
        if (g_cli == nullptr || !g_cli->isCalibrating()) {
            xSemaphoreTake(g_hw_mutex, portMAX_DELAY);
            g_controller.update(millis());
            xSemaphoreGive(g_hw_mutex);
        }
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

void cliAndTelemetryTask(void* /*pvParameters*/) {
    uint32_t last_log_ms = 0;

    for (;;) {
        if (g_cli != nullptr) {
            g_cli->poll();
        }

        const uint32_t now = millis();
        if ((g_cli == nullptr || !g_cli->isCalibrating()) && (now - last_log_ms >= kTelemetryMs)) {
            last_log_ms = now;
            xSemaphoreTake(g_hw_mutex, portMAX_DELAY);
            const auto mode  = static_cast<uint8_t>(g_controller.mode());
            const auto fault = static_cast<uint8_t>(g_controller.fault());
            const auto imu   = g_controller.lastImu();
            const auto cmd   = g_controller.activeCmd();
            xSemaphoreGive(g_hw_mutex);

            Serial.printf("[HEX] mode=%u fault=%u roll=%.2f pitch=%.2f cmd=(%.2f,%.2f,%.2f)\n",
                          mode, fault, imu.roll_rad, imu.pitch_rad,
                          cmd.vx, cmd.vy, cmd.yaw_rate);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

} // namespace

void setup() {
    Serial.begin(115200);
    delay(250);
    Serial.println("\n=== Hexapod ESP32-S3 Booting ===");

    g_hw_mutex = xSemaphoreCreateMutex();
    g_policy.setYawHoldGain(kYawHoldKp);

    static tools::CalibrationCli cli_instance(
        Serial, g_mapper, g_servos, g_imu, g_feet, g_controller, g_hw_mutex
    );
    g_cli = &cli_instance;

    if (g_cli->loadFromNvs()) {
        Serial.println("[BOOT] Loaded servo calibration from NVS.");
    } else {
        Serial.println("[BOOT] Using default servo calibration.");
    }

    const bool ok = g_controller.init(millis());
    Serial.println(ok ? "[BOOT] All hardware initialized -> BOOT_SOFT_START."
                      : "[BOOT] Hardware init warning -> E_STOP (type 'help' for CLI).");

    // Core 1: deterministic 25 Hz RL control loop (higher priority)
    xTaskCreatePinnedToCore(controlTask, "ctrl_25hz", 8192, nullptr, 3, nullptr, 1);

    // Core 0: USB calibration CLI & status telemetry
    xTaskCreatePinnedToCore(cliAndTelemetryTask, "cli_io", 4096, nullptr, 1, nullptr, 0);
}

void loop() {
    // Work runs in pinned FreeRTOS tasks; keep Arduino loop idle.
    vTaskDelay(pdMS_TO_TICKS(1000));
}