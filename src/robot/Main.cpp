#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

#include "JointMapper.h"
#include "PolicyRunner.h"
#include "PolicyWeights.h"
#include "RobotController.h"
#include "hal/BNO085IMU.h"
#include "hal/GPIOFootSensors.h"
#include "hal/NRF24Link.h"
#include "hal/PCA9685ServoBus.h"
#include "hal/VisionUARTLink.h"
#include "tools/CalibrationCLI.h"

namespace {

using namespace hexapod;

constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t BOOT_SERIAL_DELAY_MILLIS = 250;
constexpr uint32_t CONTROL_PERIOD_MILLIS = 40;
constexpr uint32_t TELEMETRY_PERIOD_MILLIS = 500;
constexpr uint32_t CLI_POLL_DELAY_MILLIS = 10;
constexpr uint32_t IDLE_LOOP_DELAY_MILLIS = 1000;
constexpr float YAW_HOLD_KP = 1.2f;

constexpr uint32_t CONTROL_TASK_STACK_BYTES = 8192;
constexpr UBaseType_t CONTROL_TASK_PRIORITY = 3;
constexpr BaseType_t CONTROL_TASK_CORE = 1;
constexpr const char* CONTROL_TASK_NAME = "ctrl_25hz";

constexpr uint32_t CLI_TASK_STACK_BYTES = 4096;
constexpr UBaseType_t CLI_TASK_PRIORITY = 1;
constexpr BaseType_t CLI_TASK_CORE = 0;
constexpr const char* CLI_TASK_NAME = "cli_io";

SemaphoreHandle_t hardwareMutex = nullptr;

JointMapper mapper;
PolicyRunner policy(weights::getView());

hal::PCA9685ServoBus servos(Wire, mapper.getConfigs());
hal::BNO085IMU imu(Wire1);
hal::GPIOFootSensors feet;
hal::NRF24Link radio(SPI);
hal::VisionUARTLink vision(Serial1);

RobotController controller(imu, feet, servos, radio, policy, mapper, &vision);
tools::CalibrationCLI* calibrationCLI = nullptr;

/**
 * Runs the deterministic 25 Hz hexapod control loop pinned to Core 1.
 *
 * @param parameters unused FreeRTOS task parameter pointer
 */
void controlTask(void* parameters) {
    (void) parameters;
    TickType_t lastWakeTick = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(CONTROL_PERIOD_MILLIS);

    for (;;) {
        if (calibrationCLI == nullptr || !calibrationCLI->isCalibrating()) {
            xSemaphoreTake(hardwareMutex, portMAX_DELAY);
            controller.update(millis());
            xSemaphoreGive(hardwareMutex);
        }
        vTaskDelayUntil(&lastWakeTick, periodTicks);
    }
}

/**
 * Polls the USB calibration CLI and logs periodic status telemetry on Core 0.
 *
 * @param parameters unused FreeRTOS task parameter pointer
 */
void cliAndTelemetryTask(void* parameters) {
    (void) parameters;
    uint32_t lastLogMillis = 0;

    for (;;) {
        if (calibrationCLI != nullptr)
            calibrationCLI->poll();

        const uint32_t nowMillis = millis();
        const bool shouldLog = (calibrationCLI == nullptr || !calibrationCLI->isCalibrating()) &&
            (nowMillis - lastLogMillis >= TELEMETRY_PERIOD_MILLIS);
        if (shouldLog) {
            lastLogMillis = nowMillis;
            xSemaphoreTake(hardwareMutex, portMAX_DELAY);
            const uint8_t mode = static_cast<uint8_t>(controller.getMode());
            const uint8_t fault = static_cast<uint8_t>(controller.getFault());
            const IMUData imuSample = controller.getLastIMU();
            const VelocityCommand activeCommand = controller.getActiveCommand();
            xSemaphoreGive(hardwareMutex);

            Serial.printf("[HEX] mode=%u fault=%u roll=%.2f pitch=%.2f cmd=(%.2f,%.2f,%.2f)\n",
                          mode,
                          fault,
                          imuSample.rollRadians,
                          imuSample.pitchRadians,
                          activeCommand.velocityX,
                          activeCommand.velocityY,
                          activeCommand.yawRate);
        }

        vTaskDelay(pdMS_TO_TICKS(CLI_POLL_DELAY_MILLIS));
    }
}

}

/**
 * Initializes serial communication, NVS calibration, hardware peripherals, and dual-core FreeRTOS tasks.
 */
void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(BOOT_SERIAL_DELAY_MILLIS);
    Serial.println("\n=== Hexapod ESP32-S3 Booting ===");

    hardwareMutex = xSemaphoreCreateMutex();
    policy.setYawHoldGain(YAW_HOLD_KP);

    static tools::CalibrationCLI cliInstance(
        Serial, mapper, servos, imu, feet, controller, hardwareMutex
    );
    calibrationCLI = &cliInstance;

    Serial.println(calibrationCLI->loadFromNVS()
        ? "[BOOT] Loaded servo calibration from NVS."
        : "[BOOT] Using default servo calibration.");

    const bool initialized = controller.init(millis());
    Serial.println(initialized
        ? "[BOOT] All hardware initialized -> BOOT_SOFT_START."
        : "[BOOT] Hardware init warning -> E_STOP (type 'help' for CLI).");

    xTaskCreatePinnedToCore(
        controlTask,
        CONTROL_TASK_NAME,
        CONTROL_TASK_STACK_BYTES,
        nullptr,
        CONTROL_TASK_PRIORITY,
        nullptr,
        CONTROL_TASK_CORE
    );
    xTaskCreatePinnedToCore(
        cliAndTelemetryTask,
        CLI_TASK_NAME,
        CLI_TASK_STACK_BYTES,
        nullptr,
        CLI_TASK_PRIORITY,
        nullptr,
        CLI_TASK_CORE
    );
}

/**
 * Keeps the default Arduino loop task idle while dedicated FreeRTOS tasks run on both cores.
 */
void loop() {
    vTaskDelay(pdMS_TO_TICKS(IDLE_LOOP_DELAY_MILLIS));
}
