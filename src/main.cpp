#include <Arduino.h>
#include <mbed.h>

#include "imu_fifo.h"
#include "teleplot_output.h"
#include "seizure_task.h"


/*
 * Output options
 *
 * SHOW_RAW_TELEPLOT  1 = stream every raw six-axis sample in Teleplot format
 *                    (useful for checking acquisition; very chatty).
 * FEATURES_AS_CSV    1 = one CSV line per window (for tools/features.py).
 *                    0 = features in Teleplot format (">a_rms:0.012") to plot live.
 */
#define SHOW_RAW_TELEPLOT 0
#define FEATURES_AS_CSV   1


/*
 * Threads in this program:
 *
 *   IMU_FIFO_Task  (lib/IMU)      FIFO interrupt -> read IMU -> ring buffer
 *   Seizure_Task   (lib/Seizure)  ring buffer -> DSP -> detector -> LED + mailbox
 *   main loop      (this file)    mailbox -> serial output
 */


/*
 * Which detector checks failed for a window ("-" = window was a candidate).
 */
static void printReasons(uint8_t r) {
    if (r == 0) { Serial.print('-'); return; }
    bool first = true;
    auto add = [&](uint8_t bit, const char* name) {
        if (r & bit) { if (!first) Serial.print('|'); Serial.print(name); first = false; }
    };
    add(dsp::R_QUALITY, "QUALITY");
    add(dsp::R_ENERGY,  "ENERGY");
    add(dsp::R_ROTATE,  "ROTATION");
    add(dsp::R_FREQ,    "FREQ");
    add(dsp::R_RHYTHM,  "RHYTHM");
    add(dsp::R_BAND,    "BAND");
}


static void printCsv(const SeizureReport& rep) {
    const dsp::WindowResult& r = rep.features;
    const dsp::Detection& d = rep.detection;
    const dsp::Features* f[2] = {&r.acc, &r.gyr};

    Serial.print(r.last_sequence);
    for (int i = 0; i < 2; ++i) {
        Serial.print(','); Serial.print(f[i]->rms, 4);
        Serial.print(','); Serial.print(f[i]->dom_freq, 2);
        Serial.print(','); Serial.print(f[i]->periodicity, 3);
        Serial.print(','); Serial.print(f[i]->band_ratio, 3);
        Serial.print(','); Serial.print(f[i]->p2p, 4);
    }
    Serial.print(','); Serial.print(r.quality);
    Serial.print(','); Serial.print(d.candidate ? 1 : 0);
    Serial.print(','); Serial.print(d.score);
    Serial.print(','); Serial.print(dsp::state_name(d.state));
    Serial.print(','); Serial.print(rep.processUs);
    Serial.print(','); printReasons(d.reasons);
    Serial.println();
}


#if !FEATURES_AS_CSV
static void printTeleplot(const SeizureReport& rep) {
    const dsp::WindowResult& r = rep.features;
    Serial.print(">a_rms:");   Serial.println(r.acc.rms, 4);
    Serial.print(">a_freq:");  Serial.println(r.acc.dom_freq, 2);
    Serial.print(">a_per:");   Serial.println(r.acc.periodicity, 3);
    Serial.print(">w_rms:");   Serial.println(r.gyr.rms, 2);
    Serial.print(">w_freq:");  Serial.println(r.gyr.dom_freq, 2);
    Serial.print(">score:");   Serial.println(rep.detection.score);
    Serial.print(">state:");   Serial.println((int)rep.detection.state);
    Serial.print(">proc_us:"); Serial.println(rep.processUs);
}
#endif


void setup() {
    /*
     * Initialize serial output.
     */
    teleplotInit();

    /*
     * Start the IMU FIFO acquisition task.
     */
    imuStart();

    /*
     * Start the seizure detection task.
     */
    if (!seizureStart()) {
        Serial.println("# ERROR: could not start Seizure_Task");
    }
}


void loop() {
    static bool errorReported = false;
    static bool runningReported = false;
    static uint32_t lastHint = 0;

    /*
     * Raw samples for Teleplot (or just drain the display queue).
     */
    ImuSample sample{};
    while (imuGetDisplaySample(sample)) {
#if SHOW_RAW_TELEPLOT
        teleplotPrintImuSample(sample);
#endif
    }

    SeizureTaskState ts = seizureGetTaskState();

    if (ts == SeizureTaskState::ERROR) {
        if (!errorReported) {
            Serial.println("# ERROR: IMU failed, seizure detection stopped");
            errorReported = true;
        }
    }
    else if (ts != SeizureTaskState::RUNNING) {
        if (millis() - lastHint > 2000) {
            uint32_t copied; int attempts; float jitter; bool fallback;
            seizureGetStartupInfo(copied, attempts, jitter, fallback);

            if (copied == 0) {
                Serial.println("# Waiting for IMU data (ring buffer not full yet)...");
            } else if (attempts == 0) {
                Serial.println("# Calibrating gyro - keep the device still...");
            } else {
                Serial.print("# Calibrating gyro - keep the device still (attempt ");
                Serial.print(attempts);
                Serial.print("/5, gyro jitter ");
                Serial.print(jitter, 2);
                Serial.println(" dps, need < 2)");
            }
            lastHint = millis();
        }
    }
    else if (!runningReported) {
        float bx, by, bz;
        if (seizureGetGyroBias(bx, by, bz)) {
            Serial.print("# Gyro bias (dps): ");
            Serial.print(bx, 3); Serial.print(", ");
            Serial.print(by, 3); Serial.print(", ");
            Serial.println(bz, 3);
        }
        uint32_t copied; int attempts; float jitter; bool fallback;
        seizureGetStartupInfo(copied, attempts, jitter, fallback);
        if (fallback) {
            Serial.print("# Device never fully still; used the stillest window (jitter ");
            Serial.print(jitter, 2);
            Serial.println(" dps)");
        }
        Serial.println("# Seizure detection running");
#if FEATURES_AS_CSV
        Serial.println("seq,a_rms,a_freq,a_per,a_band,a_p2p,w_rms,w_freq,w_per,w_band,w_p2p,quality,cand,score,state,proc_us,failed");
#endif
        runningReported = true;
    }

    /*
     * Print every report the seizure task has posted.
     */
    SeizureReport rep;
    while (seizureGetReport(rep)) {
#if FEATURES_AS_CSV
        printCsv(rep);
#else
        printTeleplot(rep);
#endif
        if (rep.detection.onset) {
            Serial.println("# !!! SEIZURE DETECTED: sustained rhythmic shaking !!!");
        }
        if (rep.detection.ended) {
            Serial.print("# Seizure-like event ended after ~");
            Serial.print(rep.detection.event_windows * 2);
            Serial.println(" s");
        }
    }

    rtos::ThisThread::sleep_for(std::chrono::milliseconds(50));
}
