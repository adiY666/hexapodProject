#pragma once

#include <Arduino.h>
#include <array>
#include <atomic>
#include <cstddef>
#include "JointMapper.h"
#include "RobotController.h"
#include "../hal/BNO085IMU.h"
#include "../hal/GPIOFootSensors.h"
#include "../hal/PCA9685ServoBus.h"

namespace hexapod::tools {

/**
 * An interactive USB serial CLI for calibrating servo trims, persisting NVS settings, and inspecting live sensors.
 *
 * @author Adi
 */
class CalibrationCLI {

public:
    static constexpr size_t LINE_BUFFER_SIZE = 96;
    static constexpr size_t NVS_KEY_BUFFER_SIZE = 16;
    static constexpr size_t NULL_TERMINATOR_SIZE = 1;
    static constexpr float MIN_CALIBRATION_ZERO_MICROS = 1000.0f;
    static constexpr float MAX_CALIBRATION_ZERO_MICROS = 2000.0f;
    static constexpr int MIN_JOINT_INDEX = 0;
    static constexpr int INVALID_JOINT_INDEX = -1;
    static constexpr int DIRECTION_POSITIVE = 1;
    static constexpr int DIRECTION_NEGATIVE = -1;
    static constexpr int EXPECTED_TWO_ARGS = 2;
    static constexpr int VALID_FLAG_TRUE = 1;
    static constexpr int VALID_FLAG_FALSE = 0;
    static constexpr bool NVS_READ_ONLY = true;
    static constexpr bool NVS_READ_WRITE = false;

    static constexpr const char* NVS_NAMESPACE = "hexapod_cal";
    static constexpr const char* NVS_ZERO_KEY_FORMAT = "z%02d";
    static constexpr const char* NVS_DIRECTION_KEY_FORMAT = "d%02d";

    static constexpr const char* CMD_HELP = "help";
    static constexpr const char* CMD_HELP_SHORT = "?";
    static constexpr const char* CMD_CAL_ON = "cal on";
    static constexpr const char* CMD_CAL_OFF = "cal off";
    static constexpr const char* CMD_STOP = "stop";
    static constexpr const char* CMD_CLEAR = "clear";
    static constexpr const char* CMD_NEUTRAL = "neutral";
    static constexpr const char* CMD_TARE = "tare";
    static constexpr const char* CMD_SENSORS = "sensors";
    static constexpr const char* CMD_DUMP = "dump";
    static constexpr const char* CMD_SAVE = "save";
    static constexpr const char* CMD_RESET = "reset";
    static constexpr const char* CMD_ZERO_FORMAT = "zero %d %f";
    static constexpr const char* CMD_DIR_FORMAT = "dir %d %d";
    static constexpr const char* CMD_JOG_FORMAT = "jog %d %f";

    /**
     * Constructs a CalibrationCLI wired to the serial stream, hardware drivers, controller, and shared mutex.
     *
     * @param io            serial stream used for interactive commands and output
     * @param mapper        joint mapper storing per-joint trims and directions
     * @param servos        servo bus used for direct neutral and jog commands
     * @param imu           IMU driver used for level taring and sensor diagnostics
     * @param feet          foot sensor driver used for live switch diagnostics
     * @param controller    supervisory robot controller for emergency stop control
     * @param hardwareMutex FreeRTOS mutex protecting shared hardware bus access
     */
    CalibrationCLI(Stream& io,
                   JointMapper& mapper,
                   hal::PCA9685ServoBus& servos,
                   hal::BNO085IMU& imu,
                   hal::GPIOFootSensors& feet,
                   RobotController& controller,
                   SemaphoreHandle_t hardwareMutex);

    /**
     * Loads persisted joint zero offsets and direction signs from ESP32 NVS flash into this CalibrationCLI mapper.
     *
     * @return true if the NVS namespace was opened and read
     */
    bool loadFromNVS();

    /**
     * Saves all current joint zero offsets and direction signs from this CalibrationCLI mapper to ESP32 NVS flash.
     *
     * @return true if the NVS namespace was opened and written
     */
    bool saveToNVS();

    /**
     * Clears stored calibration entries in ESP32 NVS flash and restores default joint configurations.
     */
    void resetNVS();

    /**
     * Reads available serial characters without blocking and dispatches complete command lines on this CalibrationCLI.
     */
    void poll();

    /**
     * Returns whether this CalibrationCLI currently holds the robot in calibration mode.
     *
     * @return true while calibration mode is active and the 25 Hz policy loop is paused
     */
    bool isCalibrating() const {
        return calibrating.load();
    }

private:
    Stream& io;
    JointMapper& mapper;
    hal::PCA9685ServoBus& servos;
    hal::BNO085IMU& imu;
    hal::GPIOFootSensors& feet;
    RobotController& controller;
    SemaphoreHandle_t hardwareMutex;

    std::atomic<bool> calibrating{false};
    std::array<char, LINE_BUFFER_SIZE> lineBuffer{};
    size_t lineLength = 0;

    /**
     * Parses and routes a complete CLI command string to its corresponding handler on this CalibrationCLI.
     *
     * @param line null-terminated command line entered by the user
     */
    void handleCommand(const char* line);

    /**
     * Handles the 'help' and '?' commands by printing all supported CLI commands.
     */
    void handleHelpCommand();

    /**
     * Handles the 'cal on' and 'cal off' commands to pause or resume the 25 Hz policy loop.
     *
     * @param enable true to enter calibration mode, false to resume normal control
     */
    void handleCalibrationModeCommand(bool enable);

    /**
     * Handles the 'stop' command by latching a user emergency stop and cutting servo PWM.
     */
    void handleStopCommand();

    /**
     * Handles the 'clear' command by attempting to exit emergency stop when the robot is level.
     */
    void handleClearCommand();

    /**
     * Handles the 'neutral' command by driving all eighteen servos to their calibrated zero pulse widths.
     */
    void handleNeutralCommand();

    /**
     * Handles the 'tare' command by zeroing the BNO085 roll and pitch level offsets.
     */
    void handleTareCommand();

    /**
     * Handles the 'sensors' command by printing live IMU readings and all six foot switch states.
     */
    void handleSensorsCommand();

    /**
     * Handles the 'dump' command by printing the board, channel, zero pulse, and direction of every joint.
     */
    void handleDumpCommand();

    /**
     * Handles the 'save' command by committing current calibration trims to NVS flash.
     */
    void handleSaveCommand();

    /**
     * Handles the 'reset' command by erasing NVS trims and restoring default joint settings.
     */
    void handleResetCommand();

    /**
     * Handles the 'zero <joint> <micros>' command by updating and applying a joint's neutral pulse width.
     *
     * @param jointIndex  zero-based joint index in [0, 17]
     * @param pulseMicros neutral pulse width in microseconds
     */
    void handleZeroCommand(int jointIndex, float pulseMicros);

    /**
     * Handles the 'dir <joint> <1|-1>' command by setting a joint's mechanical direction sign.
     *
     * @param jointIndex zero-based joint index in [0, 17]
     * @param direction  joint sign, either +1 or -1
     */
    void handleDirectionCommand(int jointIndex, int direction);

    /**
     * Handles the 'jog <joint> <radians>' command by commanding one joint to a test angle in radians.
     *
     * @param jointIndex   zero-based joint index in [0, 17]
     * @param angleRadians target offset from neutral in radians
     */
    void handleJogCommand(int jointIndex, float angleRadians);
};

}
