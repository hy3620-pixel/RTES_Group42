#include "seizure_task.h"

#include <Arduino.h>
#include <mbed.h>

#include <atomic>
#include <chrono>

#include "imu_fifo.h"


namespace {


/* ================================================================
 *  1. Configuration
 * ================================================================ */

// How often the task checks the ring buffer for new samples.
// The processor itself only runs once ~2 s (104) of new samples exist.
constexpr auto POLL_PERIOD = std::chrono::milliseconds(200);

// Reports waiting for the reader (8 x 2 s = 16 s of slack).
constexpr uint32_t MAILBOX_SIZE = 8;

// Stack: the large DSP buffers are static, so this only holds small locals.
constexpr uint32_t STACK_BYTES = 6144;


/* ================================================================
 *  2. Internal objects
 * ================================================================ */

rtos::Thread seizureThread(
    osPriorityNormal,
    STACK_BYTES,
    nullptr,
    "Seizure_Task"
);

rtos::Mail<SeizureReport, MAILBOX_SIZE> reportMailbox;

// Window copied out of the ring buffer (~6 KB, static: not on the stack).
ImuWindow window;

dsp::SignalProcessor processor;
dsp::SeizureDetector detector;

std::atomic<SeizureTaskState> taskState{SeizureTaskState::STARTING};
std::atomic<uint8_t>          detState{static_cast<uint8_t>(dsp::DetState::IDLE)};
std::atomic<uint32_t>         droppedReports{0};

// Startup diagnostics (written by the task, read by other threads)
std::atomic<uint32_t> windowsCopied{0};
std::atomic<int>      calibAttempts{0};
std::atomic<uint32_t> calibJitterMilliDps{0};
std::atomic<bool>     calibFallback{false};


/* ================================================================
 *  3. LED output (XIAO RGB LED is active LOW)
 * ================================================================ */

void ledInit() {
    pinMode(LED_RED, OUTPUT);
    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_BLUE, OUTPUT);

    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);
}


void ledShow(dsp::DetState s) {
    // red = SEIZURE, blue = SUSPECT, off otherwise
    digitalWrite(LED_RED,  s == dsp::DetState::SEIZURE ? LOW : HIGH);
    digitalWrite(LED_BLUE, s == dsp::DetState::SUSPECT ? LOW : HIGH);
}


/* ================================================================
 *  4. Post a report to the mailbox
 * ================================================================ */

void postReport(
    const dsp::WindowResult& features,
    const dsp::Detection& detection,
    uint32_t processUs
) {
    SeizureReport* report = reportMailbox.try_alloc();

    if (report == nullptr) {
        // Reader is behind. Never block detection waiting for it.
        droppedReports.fetch_add(1);
        return;
    }

    report->features  = features;
    report->detection = detection;
    report->processUs = processUs;

    reportMailbox.put(report);
}


/* ================================================================
 *  5. RTOS seizure detection task
 * ================================================================ */

void seizureTask() {
    ledInit();

    taskState.store(SeizureTaskState::CALIBRATING);

    for (;;) {
        rtos::ThisThread::sleep_for(POLL_PERIOD);

        if (imuGetState() == ImuState::ERROR) {
            taskState.store(SeizureTaskState::ERROR);
            continue;
        }

        /*
         * Copy the newest 256 samples. False until the ring is full
         * (first ~5 s after start or after a FIFO recovery).
         */
        if (!imuCopyLatestWindow(window)) {
            continue;
        }

        windowsCopied.fetch_add(1);

        uint32_t t0 = micros();

        /*
         * Signal processing. update() calibrates the gyro first,
         * then returns true once per ~2 s of new samples.
         */
        dsp::WindowResult features;
        bool ready = processor.update(window, features);

        if (taskState.load() == SeizureTaskState::CALIBRATING) {
            calibAttempts.store(processor.calib_attempts());
            calibJitterMilliDps.store(
                static_cast<uint32_t>(processor.last_calib_jitter_dps() * 1000.0f)
            );

            if (processor.calibrated()) {
                calibFallback.store(processor.calib_was_fallback());
                taskState.store(SeizureTaskState::RUNNING);
            }
        }

        if (!ready) {
            continue;
        }

        /*
         * Classification.
         */
        dsp::Detection detection = detector.update(features);

        uint32_t processUs = micros() - t0;

        detState.store(static_cast<uint8_t>(detection.state));
        ledShow(detection.state);

        postReport(features, detection, processUs);
    }
}


} // namespace


/* ================================================================
 *  6. Public interface
 * ================================================================ */

bool seizureStart() {
    osStatus status = seizureThread.start(seizureTask);

    if (status != osOK) {
        taskState.store(SeizureTaskState::ERROR);
        return false;
    }

    return true;
}


SeizureTaskState seizureGetTaskState() {
    return taskState.load();
}


dsp::DetState seizureGetState() {
    return static_cast<dsp::DetState>(detState.load());
}


bool seizureGetReport(SeizureReport& report) {
    SeizureReport* received = reportMailbox.try_get();

    if (received == nullptr) {
        return false;
    }

    report = *received;

    reportMailbox.free(received);

    return true;
}


bool seizureGetGyroBias(float& bx, float& by, float& bz) {
    if (!processor.calibrated()) {
        return false;
    }

    processor.gyro_bias(bx, by, bz);

    return true;
}


void seizureGetStartupInfo(uint32_t& copied, int& attempts, float& jitterDps, bool& fallback) {
    copied    = windowsCopied.load();
    attempts  = calibAttempts.load();
    jitterDps = calibJitterMilliDps.load() / 1000.0f;
    fallback  = calibFallback.load();
}


uint32_t seizureDroppedReports() {
    return droppedReports.load();
}
