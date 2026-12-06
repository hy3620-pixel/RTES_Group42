#pragma once

#include <stdint.h>

#include "dsp.h"
#include "detector.h"


/*
 * Seizure detection task
 *
 * An RTOS thread ("Seizure_Task") that, every ~2 s:
 *   1. copies the latest 256-sample window from the IMU ring buffer
 *      (imuCopyLatestWindow, written by IMU_FIFO_Task),
 *   2. runs signal processing (lib/DSP/dsp.*): filtering + features,
 *   3. runs the seizure classifier (lib/DSP/detector.*),
 *   4. drives the RGB LED (blue = suspect, red = seizure),
 *   5. posts a SeizureReport to a mailbox for other threads
 *      (main loop prints it; the BLE task can send alerts from it).
 *
 * Thread priorities:
 *   IMU_FIFO_Task   AboveNormal  (acquisition must never be delayed)
 *   Seizure_Task    Normal       (this task)
 *   main / loop()   Normal       (serial output)
 */


/*
 * One result per processed window (~every 2 s).
 */
struct SeizureReport {
    dsp::WindowResult features;    // features + quality of this window
    dsp::Detection    detection;   // classifier decision + state
    uint32_t          processUs;   // time spent processing this window (microseconds)
};


enum class SeizureTaskState : uint8_t {
    STARTING,      // thread not running yet
    CALIBRATING,   // waiting for a still window to measure gyro bias
    RUNNING,       // detecting
    ERROR          // IMU failed
};


/*
 * Start the seizure detection thread. Call after imuStart().
 * Returns true if the RTOS thread started.
 */
bool seizureStart();


/*
 * Current task state.
 */
SeizureTaskState seizureGetTaskState();


/*
 * Latest detector state (IDLE / SUSPECT / SEIZURE / COOLDOWN).
 * Safe to call from any thread.
 */
dsp::DetState seizureGetState();


/*
 * Get the next report from the mailbox.
 *
 * Nonblocking. Returns false if no new report is waiting.
 * Call from a thread, not from an ISR.
 */
bool seizureGetReport(SeizureReport& report);


/*
 * Gyro bias measured during calibration (deg/s).
 * Returns false until calibration has finished.
 */
bool seizureGetGyroBias(float& bx, float& by, float& bz);


/*
 * Diagnostics while starting up.
 *   windowsCopied  - full windows received from the IMU ring (0 = no IMU data yet)
 *   attempts       - gyro calibration attempts so far
 *   jitterDps      - gyro jitter in the last attempt (needs < 2 dps to count as still)
 *   fallback       - true if calibration timed out and used the stillest window
 */
void seizureGetStartupInfo(uint32_t& windowsCopied, int& attempts, float& jitterDps, bool& fallback);


/*
 * Number of reports dropped because the mailbox was full
 * (the reader fell behind). Should stay 0.
 */
uint32_t seizureDroppedReports();
