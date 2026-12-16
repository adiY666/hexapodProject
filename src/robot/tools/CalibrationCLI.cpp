#include "CalibrationCLI.h"

#include <Preferences.h>
#include <cstdio>
#include <cstring>

namespace hexapod::tools {

CalibrationCLI::CalibrationCLI(Stream& io,
                               JointMapper& mapper,
                               hal::PCA9685ServoBus& servos,
                               hal::BNO085IMU& imu,
                               hal::GPIOFootSensors& feet,
                               RobotController& controller,
                               SemaphoreHandle_t hardwareMutex)
    : io(io),
      mapper(mapper),
      servos(servos),
      imu(imu),
      feet(feet),
      controller(controller),
      hardwareMutex(hardwareMutex) {
}

bool CalibrationCLI::loadFromNVS() {
    Preferences preferences;
    if (!preferences.begin(NVS_NAMESPACE, NVS_READ_ONLY))
        return false;

    std::array<char, NVS_KEY_BUFFER_SIZE> key{};
    for (int i = 0; i < ACTION_DIM; ++i) {
        JointConfig& config = mapper.getJointConfig(i);
        std::snprintf(key.data(), key.size(), NVS_ZERO_KEY_FORMAT, i);
        config.zeroMicros = preferences.getFloat(key.data(), config.zeroMicros);
        std::snprintf(key.data(), key.size(), NVS_DIRECTION_KEY_FORMAT, i);
        config.direction = preferences.getFloat(key.data(), config.direction);
    }
    preferences.end();
    return true;
}

bool CalibrationCLI::saveToNVS() {
    Preferences preferences;
    if (!preferences.begin(NVS_NAMESPACE, NVS_READ_WRITE))
        return false;

    std::array<char, NVS_KEY_BUFFER_SIZE> key{};
    for (int i = 0; i < ACTION_DIM; ++i) {
        const JointConfig& config = mapper.getJointConfig(i);
        std::snprintf(key.data(), key.size(), NVS_ZERO_KEY_FORMAT, i);
        preferences.putFloat(key.data(), config.zeroMicros);
        std::snprintf(key.data(), key.size(), NVS_DIRECTION_KEY_FORMAT, i);
        preferences.putFloat(key.data(), config.direction);
    }
    preferences.end();
    return true;
}

void CalibrationCLI::resetNVS() {
    Preferences preferences;
    if (preferences.begin(NVS_NAMESPACE, NVS_READ_WRITE)) {
        preferences.clear();
        preferences.end();
    }
    const JointMapper::ConfigArray defaults = JointMapper::makeDefaultConfigs();
    for (int i = 0; i < ACTION_DIM; ++i) {
        mapper.getJointConfig(i) = defaults[i];
    }
}

void CalibrationCLI::poll() {
    while (io.available() > 0) {
        const char ch = static_cast<char>(io.read());
        if (ch == '\r')
            continue;
        if (ch == '\n') {
            lineBuffer[lineLength] = '\0';
            if (lineLength > 0)
                handleCommand(lineBuffer.data());
            lineLength = 0;
        } else if (lineLength + NULL_TERMINATOR_SIZE < lineBuffer.size()) {
            lineBuffer[lineLength++] = ch;
        }
    }
}

void CalibrationCLI::handleCommand(const char* line) {
    if (std::strcmp(line, CMD_HELP) == 0 || std::strcmp(line, CMD_HELP_SHORT) == 0) {
        handleHelpCommand();
        return;
    }
    if (std::strcmp(line, CMD_CAL_ON) == 0) {
        handleCalibrationModeCommand(true);
        return;
    }
    if (std::strcmp(line, CMD_CAL_OFF) == 0) {
        handleCalibrationModeCommand(false);
        return;
    }
    if (std::strcmp(line, CMD_STOP) == 0) {
        handleStopCommand();
        return;
    }
    if (std::strcmp(line, CMD_CLEAR) == 0) {
        handleClearCommand();
        return;
    }
    if (std::strcmp(line, CMD_NEUTRAL) == 0) {
        handleNeutralCommand();
        return;
    }
    if (std::strcmp(line, CMD_TARE) == 0) {
        handleTareCommand();
        return;
    }
    if (std::strcmp(line, CMD_SENSORS) == 0) {
        handleSensorsCommand();
        return;
    }
    if (std::strcmp(line, CMD_DUMP) == 0) {
        handleDumpCommand();
        return;
    }
    if (std::strcmp(line, CMD_SAVE) == 0) {
        handleSaveCommand();
        return;
    }
    if (std::strcmp(line, CMD_RESET) == 0) {
        handleResetCommand();
        return;
    }

    int jointIndex = INVALID_JOINT_INDEX;
    float floatValue = 0.0f;
    if (std::sscanf(line, CMD_ZERO_FORMAT, &jointIndex, &floatValue) == EXPECTED_TWO_ARGS) {
        handleZeroCommand(jointIndex, floatValue);
        return;
    }

    int direction = 0;
    if (std::sscanf(line, CMD_DIR_FORMAT, &jointIndex, &direction) == EXPECTED_TWO_ARGS) {
        handleDirectionCommand(jointIndex, direction);
        return;
    }

    if (std::sscanf(line, CMD_JOG_FORMAT, &jointIndex, &floatValue) == EXPECTED_TWO_ARGS) {
        handleJogCommand(jointIndex, floatValue);
        return;
    }

    io.printf("[CLI] Unknown command: '%s'. Type 'help'.\n", line);
}

void CalibrationCLI::handleHelpCommand() {
    io.println("--- Hexapod Calibration CLI ---");
    io.println("  cal on | cal off          Pause/resume 25 Hz policy loop");
    io.println("  neutral                   Move all 18 servos to zeroMicros");
    io.println("  zero <0..17> <us>         Set & apply neutral pulse (1000..2000)");
    io.println("  dir  <0..17> <1|-1>       Set joint direction sign");
    io.println("  jog  <0..17> <rad>        Move one joint by angle in radians");
    io.println("  tare                      Zero IMU roll/pitch level offset");
    io.println("  sensors                   Print live IMU & 6 foot switches");
    io.println("  dump | save | reset       Print, save to NVS, or reset trims");
    io.println("  stop | clear              Trigger or clear E-STOP");
}

void CalibrationCLI::handleCalibrationModeCommand(bool enable) {
    calibrating.store(enable);
    io.println(enable
        ? "[CLI] Calibration mode ON (25 Hz policy paused)."
        : "[CLI] Calibration mode OFF (resuming controller).");
}

void CalibrationCLI::handleStopCommand() {
    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    controller.triggerESTOP(FaultCode::USER_ESTOP);
    xSemaphoreGive(hardwareMutex);
    io.println("[CLI] E-STOP latched; all servo PWM disabled.");
}

void CalibrationCLI::handleClearCommand() {
    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    const bool cleared = controller.clearESTOP(millis());
    xSemaphoreGive(hardwareMutex);
    io.println(cleared
        ? "[CLI] E-STOP cleared -> BOOT_SOFT_START."
        : "[CLI] Cannot clear E-STOP (check IMU level/health).");
}

void CalibrationCLI::handleNeutralCommand() {
    if (!calibrating.load()) {
        io.println("[CLI] Run 'cal on' first.");
        return;
    }
    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    servos.writeAll(mapper.anglesToTicks(JointAngles{}));
    xSemaphoreGive(hardwareMutex);
    io.println("[CLI] All 18 servos set to calibrated neutral.");
}

void CalibrationCLI::handleTareCommand() {
    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    imu.tare();
    xSemaphoreGive(hardwareMutex);
    io.println("[CLI] IMU roll/pitch tared to current orientation.");
}

void CalibrationCLI::handleSensorsCommand() {
    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    const uint32_t nowMillis = millis();
    const IMUData imuSample = imu.read(nowMillis);
    const FootTouch footSample = feet.read(nowMillis);
    xSemaphoreGive(hardwareMutex);

    io.printf("IMU valid=%d roll=%.3f pitch=%.3f gyro=(%.3f, %.3f, %.3f)\n",
              imuSample.valid ? VALID_FLAG_TRUE : VALID_FLAG_FALSE,
              imuSample.rollRadians,
              imuSample.pitchRadians,
              imuSample.gyroX,
              imuSample.gyroY,
              imuSample.gyroZ);
    io.printf("Feet [RF RM RR LF LM LR]: %.0f %.0f %.0f %.0f %.0f %.0f\n",
              footSample[LEG_RF],
              footSample[LEG_RM],
              footSample[LEG_RR],
              footSample[LEG_LF],
              footSample[LEG_LM],
              footSample[LEG_LR]);
}

void CalibrationCLI::handleDumpCommand() {
    for (int i = 0; i < ACTION_DIM; ++i) {
        const JointConfig& config = mapper.getJointConfig(i);
        io.printf("  J%02d [B%u CH%02u] zero=%.1f us  dir=%+.0f\n",
                  i,
                  config.boardIndex,
                  config.channel,
                  config.zeroMicros,
                  config.direction);
    }
}

void CalibrationCLI::handleSaveCommand() {
    io.println(saveToNVS()
        ? "[CLI] Calibration saved to NVS flash."
        : "[CLI] Failed to save to NVS.");
}

void CalibrationCLI::handleResetCommand() {
    resetNVS();
    io.println("[CLI] NVS cleared and defaults restored.");
}

void CalibrationCLI::handleZeroCommand(int jointIndex, float pulseMicros) {
    const bool outOfRange = !calibrating.load() ||
        jointIndex < MIN_JOINT_INDEX ||
        jointIndex >= ACTION_DIM ||
        pulseMicros < MIN_CALIBRATION_ZERO_MICROS ||
        pulseMicros > MAX_CALIBRATION_ZERO_MICROS;
    if (outOfRange) {
        io.println("[CLI] Usage (in cal on): zero <0..17> <1000..2000>");
        return;
    }

    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    JointConfig& config = mapper.getJointConfig(jointIndex);
    config.zeroMicros = pulseMicros;
    servos.writeSingle(config.boardIndex, config.channel, mapper.pulseMicrosToTicks(pulseMicros));
    xSemaphoreGive(hardwareMutex);
    io.printf("[CLI] Joint %d zeroMicros=%.1f applied.\n", jointIndex, pulseMicros);
}

void CalibrationCLI::handleDirectionCommand(int jointIndex, int direction) {
    const bool validDirection = (direction == DIRECTION_POSITIVE || direction == DIRECTION_NEGATIVE);
    if (jointIndex < MIN_JOINT_INDEX || jointIndex >= ACTION_DIM || !validDirection) {
        io.println("[CLI] Usage: dir <0..17> <1|-1>");
        return;
    }

    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    mapper.getJointConfig(jointIndex).direction = static_cast<float>(direction);
    xSemaphoreGive(hardwareMutex);
    io.printf("[CLI] Joint %d direction=%d.\n", jointIndex, direction);
}

void CalibrationCLI::handleJogCommand(int jointIndex, float angleRadians) {
    if (!calibrating.load() || jointIndex < MIN_JOINT_INDEX || jointIndex >= ACTION_DIM) {
        io.println("[CLI] Usage (in cal on): jog <0..17> <rad>");
        return;
    }

    xSemaphoreTake(hardwareMutex, portMAX_DELAY);
    const JointConfig& config = mapper.getJointConfig(jointIndex);
    const float pulseMicros = config.zeroMicros + config.direction * angleRadians * config.microsPerRadian;
    servos.writeSingle(config.boardIndex, config.channel, mapper.pulseMicrosToTicks(pulseMicros));
    xSemaphoreGive(hardwareMutex);
    io.printf("[CLI] Joint %d jogged to %.3f rad (%.1f us).\n", jointIndex, angleRadians, pulseMicros);
}

}
