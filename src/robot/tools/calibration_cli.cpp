#include "calibration_cli.h"
#include <Preferences.h>
#include <cstdio>
#include <cstring>

namespace hexapod::tools {

namespace {
constexpr const char* kNvsNamespace = "hexapod_cal";
}

CalibrationCli::CalibrationCli(Stream& io,
                               JointMapper& mapper,
                               hal::Pca9685ServoBus& servos,
                               hal::Bno085Imu& imu,
                               hal::GpioFootSensors& feet,
                               RobotController& controller,
                               SemaphoreHandle_t hw_mutex)
    : io_(io),
      mapper_(mapper),
      servos_(servos),
      imu_(imu),
      feet_(feet),
      controller_(controller),
      hw_mutex_(hw_mutex) {}

bool CalibrationCli::loadFromNvs() {
    Preferences prefs;
    if (!prefs.begin(kNvsNamespace, true)) {
        return false;
    }
    char key[16];
    for (int i = 0; i < kActDim; ++i) {
        auto& cfg = mapper_.jointConfig(i);
        std::snprintf(key, sizeof(key), "z%02d", i);
        cfg.zero_us = prefs.getFloat(key, cfg.zero_us);
        std::snprintf(key, sizeof(key), "d%02d", i);
        cfg.direction = prefs.getFloat(key, cfg.direction);
    }
    prefs.end();
    return true;
}

bool CalibrationCli::saveToNvs() {
    Preferences prefs;
    if (!prefs.begin(kNvsNamespace, false)) {
        return false;
    }
    char key[16];
    for (int i = 0; i < kActDim; ++i) {
        const auto& cfg = mapper_.jointConfig(i);
        std::snprintf(key, sizeof(key), "z%02d", i);
        prefs.putFloat(key, cfg.zero_us);
        std::snprintf(key, sizeof(key), "d%02d", i);
        prefs.putFloat(key, cfg.direction);
    }
    prefs.end();
    return true;
}

void CalibrationCli::resetNvs() {
    Preferences prefs;
    if (prefs.begin(kNvsNamespace, false)) {
        prefs.clear();
        prefs.end();
    }
    const auto defaults = JointMapper::makeDefaultConfigs();
    for (int i = 0; i < kActDim; ++i) {
        mapper_.jointConfig(i) = defaults[i];
    }
}

void CalibrationCli::poll() {
    while (io_.available() > 0) {
        const char ch = static_cast<char>(io_.read());
        if (ch == '\r') continue;
        if (ch == '\n') {
            line_buf_[line_len_] = '\0';
            if (line_len_ > 0) {
                handleCommand(line_buf_);
            }
            line_len_ = 0;
        } else if (line_len_ + 1 < sizeof(line_buf_)) {
            line_buf_[line_len_++] = ch;
        }
    }
}

void CalibrationCli::handleCommand(const char* line) {
    int idx = -1;
    float val = 0.0f;

    if (std::strcmp(line, "help") == 0 || std::strcmp(line, "?") == 0) {
        printHelp();
        return;
    }

    if (std::strcmp(line, "cal on") == 0) {
        calibrating_.store(true);
        io_.println("[CLI] Calibration mode ON (25 Hz policy paused).");
        return;
    }

    if (std::strcmp(line, "cal off") == 0) {
        calibrating_.store(false);
        io_.println("[CLI] Calibration mode OFF (resuming controller).");
        return;
    }

    if (std::strcmp(line, "stop") == 0) {
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        controller_.triggerEstop(FaultCode::USER_ESTOP);
        xSemaphoreGive(hw_mutex_);
        io_.println("[CLI] E-STOP latched; all servo PWM disabled.");
        return;
    }

    if (std::strcmp(line, "clear") == 0) {
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        const bool ok = controller_.clearEstop(millis());
        xSemaphoreGive(hw_mutex_);
        io_.println(ok ? "[CLI] E-STOP cleared -> BOOT_SOFT_START."
                       : "[CLI] Cannot clear E-STOP (check IMU level/health).");
        return;
    }

    if (std::strcmp(line, "neutral") == 0) {
        if (!calibrating_.load()) {
            io_.println("[CLI] Run 'cal on' first.");
            return;
        }
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        servos_.writeAll(mapper_.anglesToTicks(JointAngles{}));
        xSemaphoreGive(hw_mutex_);
        io_.println("[CLI] All 18 servos set to calibrated neutral.");
        return;
    }

    if (std::strcmp(line, "tare") == 0) {
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        imu_.tare();
        xSemaphoreGive(hw_mutex_);
        io_.println("[CLI] IMU roll/pitch tared to current orientation.");
        return;
    }

    if (std::strcmp(line, "sensors") == 0) {
        printSensors();
        return;
    }

    if (std::strcmp(line, "dump") == 0) {
        printConfig();
        return;
    }

    if (std::strcmp(line, "save") == 0) {
        io_.println(saveToNvs() ? "[CLI] Calibration saved to NVS flash."
                                : "[CLI] Failed to save to NVS.");
        return;
    }

    if (std::strcmp(line, "reset") == 0) {
        resetNvs();
        io_.println("[CLI] NVS cleared and defaults restored.");
        return;
    }

    // Set neutral pulse width: "zero <joint 0..17> <pulse_us 1000..2000>"
    if (std::sscanf(line, "zero %d %f", &idx, &val) == 2) {
        if (!calibrating_.load() || idx < 0 || idx >= kActDim || val < 1000.0f || val > 2000.0f) {
            io_.println("[CLI] Usage (in cal on): zero <0..17> <1000..2000>");
            return;
        }
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        auto& cfg = mapper_.jointConfig(idx);
        cfg.zero_us = val;
        servos_.writeSingle(cfg.board_idx, cfg.channel, mapper_.pulseUsToTicks(val));
        xSemaphoreGive(hw_mutex_);
        io_.printf("[CLI] Joint %d zero_us=%.1f applied.\n", idx, val);
        return;
    }

    // Flip joint direction: "dir <joint 0..17> <1|-1>"
    int dir = 0;
    if (std::sscanf(line, "dir %d %d", &idx, &dir) == 2) {
        if (idx < 0 || idx >= kActDim || (dir != 1 && dir != -1)) {
            io_.println("[CLI] Usage: dir <0..17> <1|-1>");
            return;
        }
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        mapper_.jointConfig(idx).direction = static_cast<float>(dir);
        xSemaphoreGive(hw_mutex_);
        io_.printf("[CLI] Joint %d direction=%d.\n", idx, dir);
        return;
    }

    // Jog a single joint in radians: "jog <joint 0..17> <rad>"
    if (std::sscanf(line, "jog %d %f", &idx, &val) == 2) {
        if (!calibrating_.load() || idx < 0 || idx >= kActDim) {
            io_.println("[CLI] Usage (in cal on): jog <0..17> <rad>");
            return;
        }
        xSemaphoreTake(hw_mutex_, portMAX_DELAY);
        const auto& cfg = mapper_.jointConfig(idx);
        const float pulse_us = cfg.zero_us + cfg.direction * val * cfg.us_per_rad;
        servos_.writeSingle(cfg.board_idx, cfg.channel, mapper_.pulseUsToTicks(pulse_us));
        xSemaphoreGive(hw_mutex_);
        io_.printf("[CLI] Joint %d jogged to %.3f rad (%.1f us).\n", idx, val, pulse_us);
        return;
    }

    io_.printf("[CLI] Unknown command: '%s'. Type 'help'.\n", line);
}

void CalibrationCli::printHelp() {
    io_.println("--- Hexapod Calibration CLI ---");
    io_.println("  cal on | cal off          Pause/resume 25 Hz policy loop");
    io_.println("  neutral                   Move all 18 servos to zero_us");
    io_.println("  zero <0..17> <us>         Set & apply neutral pulse (1000..2000)");
    io_.println("  dir  <0..17> <1|-1>       Set joint direction sign");
    io_.println("  jog  <0..17> <rad>        Move one joint by angle in radians");
    io_.println("  tare                      Zero IMU roll/pitch level offset");
    io_.println("  sensors                   Print live IMU & 6 foot switches");
    io_.println("  dump | save | reset       Print, save to NVS, or reset trims");
    io_.println("  stop | clear              Trigger or clear E-STOP");
}

void CalibrationCli::printConfig() {
    for (int i = 0; i < kActDim; ++i) {
        const auto& c = mapper_.jointConfig(i);
        io_.printf("  J%02d [B%u CH%02u] zero=%.1f us  dir=%+.0f\n",
                   i, c.board_idx, c.channel, c.zero_us, c.direction);
    }
}

void CalibrationCli::printSensors() {
    xSemaphoreTake(hw_mutex_, portMAX_DELAY);
    const uint32_t now = millis();
    const ImuData imu = imu_.read(now);
    const FootTouch feet = feet_.read(now);
    xSemaphoreGive(hw_mutex_);

    io_.printf("IMU valid=%d roll=%.3f pitch=%.3f gyro=(%.3f, %.3f, %.3f)\n",
               imu.valid ? 1 : 0, imu.roll_rad, imu.pitch_rad,
               imu.gyro_x, imu.gyro_y, imu.gyro_z);
    io_.printf("Feet [RF RM RR LF LM LR]: %.0f %.0f %.0f %.0f %.0f %.0f\n",
               feet[0], feet[1], feet[2], feet[3], feet[4], feet[5]);
}

}

